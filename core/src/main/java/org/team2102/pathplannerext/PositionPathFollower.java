package org.team2102.pathplannerext;

import java.util.ArrayDeque;
import java.util.Iterator;
import java.util.List;

import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Follows a PathPlanner trajectory by <b>position</b> instead of by time.
 * <p>
 * Every loop it finds the point on the path closest to the robot (searching forward only, so a
 * path that crosses itself can't make it jump), and uses the trajectory's speed profile at that
 * point. Because progress comes from where the robot is rather than from a clock, a robot that is
 * blocked or pushed off the path simply resumes from where it is instead of chasing a setpoint
 * that has run ahead.
 * <p>
 * The commanded field-relative velocity is:
 * <ul>
 *   <li>along the path: the higher of the profiled speed at the robot's progress point and a short
 *       time ahead of it (the speed lookahead), in the path's direction at the robot (or a short time ahead, with the
 *       direction lookahead);</li>
 *   <li>plus a sideways correction proportional to the cross-track error;</li>
 *   <li>with the corrections rate-limited to the maximum acceleration, so recovering from a bump
 *       doesn't lurch (the path's own planned changes in velocity are not limited).</li>
 * </ul>
 * Near the end of the path it switches to a drive-to-pose controller so the robot settles exactly
 * on the final point. Rotation follows the trajectory's holonomic rotation at the progress point,
 * with the planned turn rate scaled by how fast the robot is being commanded along the path
 * compared with the plan (the heading is looked up by position, not time). A heading override
 * (see {@link HeadingOverrides}) can take over the heading in event-marker zones.
 * <p>
 * This class has no dependency on any command framework; wrap it in a command (see
 * {@link PathFollowCommands}).
 */
public class PositionPathFollower {
    /**
     * Tuning parameters.
     *
     * @param crossTrackKp      sideways correction, (m/s) per meter of cross-track error
     * @param maxCrossTrackSpeed cap on the sideways correction speed, m/s
     * @param endTranslationKp  drive-to-pose gain in the end zone, (m/s) per meter of error
     * @param rotationKp        heading gain, (rad/s) per radian of error
     * @param maxAccel          limit on the unplanned change of commanded velocity (corrections,
     *                          recovery, end-zone hand-off), m/s². The path's own planned
     *                          velocity changes, such as turning through corners, are not limited.
     * @param brakingDecel      deceleration used to plan stopping at the end of the path, m/s². The
     *                          speed is capped so the robot can slow to the goal end velocity
     *                          within the remaining distance at this rate, even if the path
     *                          profile brakes harder. Keep it below maxAccel to allow for
     *                          drivetrain lag; lower it if the robot overshoots the end.
     * @param speedLookahead    how far ahead (in trajectory time) to read the speed, s. Gets the
     *                          robot moving from rest; larger values speed up earlier. Only used
     *                          when higher than the speed at the robot, so it never brakes early.
     * @param directionLookahead how far ahead (in trajectory time) to read the direction of travel, s.
     *                          0 = the path's direction at the robot. Larger values turn earlier and
     *                          cut the inside of curves; a small value can offset steering lag.
     * @param searchDistance    how far ahead along the path to search for the closest point, m
     * @param endZoneDistance   distance from the end at which drive-to-pose takes over, m (it also
     *                          takes over once the lookahead reaches past the end of the trajectory)
     * @param positionTolerance finished when within this distance of the end, m
     * @param rotationTolerance finished when within this angle of the final heading, rad
     * @param finishedSpeed     and when both the commanded speed and the robot's measured speed are
     *                          at or below this, m/s (so the path doesn't end while the robot is
     *                          still coasting toward, or past, the end point)
     * @param stallDistance     stalled when progress toward the end advances less than this over
     *                          stallTime, m
     * @param stallTime         time window for stall detection, s
     * @param stallSpeed        cap on the speed along the path while stalled, m/s (0 = stop and wait).
     *                          The sideways correction still applies.
     * @param settleTime        once within settleTolerance of the end this long, finish even if not
     *                          within positionTolerance, s
     * @param settleTolerance   the looser tolerance used with settleTime, m
     * @param pathTimeout       give up on the path after this long and let the auto continue, s,
     *                          but only if within pathTimeoutDistance of the end. Infinite (the
     *                          default) = never give up.
     * @param pathTimeoutDistance pathTimeout only ends the path if the robot is within this distance of
     *                          the end point; further away it keeps trying, m
     * @param startTolerance    if the robot is further than this from the path's start when the path
     *                          begins, the path doesn't run: the robot holds still and an error is
     *                          reported, m (infinite = never refuse)
     */
    public record Config(
            double crossTrackKp,
            double maxCrossTrackSpeed,
            double endTranslationKp,
            double rotationKp,
            double maxAccel,
            double brakingDecel,
            double speedLookahead,
            double directionLookahead,
            double searchDistance,
            double endZoneDistance,
            double positionTolerance,
            double rotationTolerance,
            double finishedSpeed,
            double stallDistance,
            double stallTime,
            double stallSpeed,
            double settleTime,
            double settleTolerance,
            double pathTimeout,
            double pathTimeoutDistance,
            double startTolerance) {

        /**
         * The built-in starting values, tuned in simulation (October 2026). These never change at
         * run time; teams set their own defaults with {@link AutoConfig#setDefaults}, usually
         * starting from these, and should retune on their robot.
         */
        public static Config builtIn() {
            return new Config(
                4.6, // crossTrackKp
                1.5, // maxCrossTrackSpeed
                4.0, // endTranslationKp
                6.0, // rotationKp
                6.0, // maxAccel
                2.5, // brakingDecel
                0.20, // speedLookahead
                0.10, // directionLookahead
                1.0, // searchDistance
                0.10, // endZoneDistance
                0.03, // positionTolerance
                Math.toRadians(2.0), // rotationTolerance
                0.10, // finishedSpeed
                0.05, // stallDistance
                0.5, // stallTime
                1.0, // stallSpeed
                1.0, // settleTime
                0.10, // settleTolerance
                Double.POSITIVE_INFINITY, // pathTimeout
                0.5, // pathTimeoutDistance
                0.5); // startTolerance
        }

        /*
         * "with" methods: each returns a new Config with one value changed, leaving the original
         * untouched, e.g. Config.builtIn().withEndZoneDistance(0.08).withCrossTrackKp(4.0)
         */

        /** Returns a copy with a different sideways correction gain, (m/s) per meter. */
        public Config withCrossTrackKp(double value) {
            return new Config(value, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different cap on the sideways correction speed, m/s. */
        public Config withMaxCrossTrackSpeed(double value) {
            return new Config(crossTrackKp, value, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different end-zone drive-to-pose gain, (m/s) per meter. */
        public Config withEndTranslationKp(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, value, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different heading gain, (rad/s) per radian. */
        public Config withRotationKp(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, value, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different limit on the unplanned change of commanded velocity, m/s². */
        public Config withMaxAccel(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, value, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different deceleration used to plan stopping at the end of the path, m/s². */
        public Config withBrakingDecel(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, value, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different how far ahead in trajectory time to read the speed, s. */
        public Config withSpeedLookahead(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, value, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different how far ahead in trajectory time to read the direction of travel, s. */
        public Config withDirectionLookahead(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, value, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different how far ahead along the path to search for the closest point, m. */
        public Config withSearchDistance(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, value, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different distance from the end at which drive-to-pose takes over, m. */
        public Config withEndZoneDistance(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, value, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different finished within this distance of the end, m. */
        public Config withPositionTolerance(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, value, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different finished within this angle of the final heading, radians. */
        public Config withRotationTolerance(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, value, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different speed at or below which the command and robot count as stopped, m/s. */
        public Config withFinishedSpeed(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, value, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different stall detection distance, m. */
        public Config withStallDistance(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, value, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different stall detection time window, s. */
        public Config withStallTime(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, value, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different speed cap while stalled, m/s. */
        public Config withStallSpeed(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, value, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different settle time, s. */
        public Config withSettleTime(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, value, settleTolerance, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different looser tolerance used with settleTime, m. */
        public Config withSettleTolerance(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, value, pathTimeout, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different time after which to give up on the path, s. */
        public Config withPathTimeout(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, value, pathTimeoutDistance, startTolerance);
        }

        /** Returns a copy with a different distance from the end within which pathTimeout may end the path, m. */
        public Config withPathTimeoutDistance(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, value, startTolerance);
        }

        /** Returns a copy with a different maximum distance from the path's start at which it may begin, m. */
        public Config withStartTolerance(double value) {
            return new Config(crossTrackKp, maxCrossTrackSpeed, endTranslationKp, rotationKp, maxAccel, brakingDecel, speedLookahead, directionLookahead, searchDistance, endZoneDistance, positionTolerance, rotationTolerance, finishedSpeed, stallDistance, stallTime, stallSpeed, settleTime, settleTolerance, pathTimeout, pathTimeoutDistance, value);
        }
    }

    /** Why a path ended. */
    public enum FinishReason {
        /** Still running. */
        NONE,
        /** Reached the end within positionTolerance (or drove through the end of a non-stopping path). */
        TOLERANCE,
        /** Within settleTolerance after settleTime in the end zone. */
        SETTLE_TIMEOUT,
        /** Gave up after pathTimeout. */
        PATH_TIMEOUT
    }

    private final PathPlannerTrajectory m_trajectory;
    private final List<PathPlannerTrajectoryState> m_states;
    private final double[] m_cumulativeDistance;
    private final double m_totalDistance;
    private final double m_goalEndVelocity;
    private final double m_maxPathSpeed;
    private final Config m_config;

    /*
     * Progress may advance by at most this much more than twice the distance the robot moved since
     * the last loop (twice, because on the inside of a curve the closest point moves faster than
     * the robot). Stops progress racing ahead when the robot is far from the path.
     */
    private static final double kProgressMargin = 0.05;

    /* In the end zone, further than this from the end point the speed is limited to maxCrossTrackSpeed, m. */
    private static final double kMaxEndZoneSpeedDistance = 0.5;

    // Progress state
    private int m_segment;          // robot is between state m_segment and m_segment + 1
    private double m_segmentFraction;
    private double m_progressTime;  // trajectory time at the progress point
    private boolean m_inEndZone;
    private boolean m_finished;
    private Translation2d m_lastCommand = new Translation2d();
    private Translation2d m_lastPlanned; // the path's own velocity last loop (null in the end zone)
    private FinishReason m_finishReason = FinishReason.NONE;

    // Stall detection: recent {time, distance to go} samples, and time spent in the end zone
    private final ArrayDeque<double[]> m_stallHistory = new ArrayDeque<>();
    private double m_time;
    private double m_settleStartTime = Double.NaN; // when the robot first came within settleTolerance
    private boolean m_stalled;
    private Translation2d m_lastPosition;           // for limiting how fast progress can advance

    /*
     * Cap on how fast the path's own planned velocity is passed through unlimited, m/s². Far above
     * what any FRC robot can grip; it only stops a glitch (e.g. a sharp corner in the path, or
     * progress jumping after a bump) from passing an instant velocity jump straight to the robot.
     */
    private static final double kMaxPlannedAccel = 25.0;

    /**
     * Speed added to both the commanded and planned speeds when scaling the turn-rate feedforward
     * (see rotationRateScale), so the ratio is well behaved near zero speed: this fraction of the
     * path's top speed. A fraction rather than a fixed speed, so it means the same on a slow robot
     * as on a fast one (7% of a 3.5 m/s path is 0.25 m/s; of a 0.8 m/s path, 0.056 m/s).
     */
    private static final double kRotationScaleSpeedFraction = 0.07;

    /** Smallest speed added when scaling the turn-rate feedforward (a very slow path), m/s. */
    private static final double kMinRotationScaleSpeed = 0.02;

    /** The speed added when scaling the turn-rate feedforward for this path, m/s. */
    private final double m_rotationScaleSpeed;

    /** Largest scale applied to the turn-rate feedforward. */
    private static final double kMaxRotationScale = 2.0;

    /**
     * Supplies a heading override each loop (see {@link HeadingOverride}). Called after the
     * follower has updated the robot's progress, so the progress values are current.
     */
    @FunctionalInterface
    public interface HeadingSource {
        /**
         * @param progressDistance  distance along the path to the robot's progress point, m
         * @param remainingDistance distance along the path still to go, m
         * @param pathHeading       the heading the path itself wants here
         * @return the target heading, or null to use the path's heading
         */
        Rotation2d targetHeading(double progressDistance, double remainingDistance, Rotation2d pathHeading);
    }

    /*
     * Heading override blending. While an override is active, or while the heading target is
     * moving back to the path's heading after one, the target the rotation controller tracks is
     * moved toward the wanted heading: it follows the wanted heading's own rate (feedforward,
     * passed straight through) plus a catch-up rate for the remaining gap, which is proportional
     * near the target and limited further out to what can still be stopped in time. Only the
     * catch-up rate is limited to the path's max angular acceleration, and the total to its max
     * angular velocity. It plans to stop at only part of maxAngularAccel (like brakingDecel for
     * driving), so a drivetrain that lags its turn command doesn't overshoot: in testing with a
     * 0.05 s lag, braking at the full rate overshot a 90 degree override by about 8 degrees.
     */
    /** Gain on the gap between the blended heading target and the wanted heading, 1/s. */
    private static final double kHeadingBlendGain = 6.0;
    /** Fraction of the path's max angular acceleration used to plan stopping on the new heading. */
    private static final double kHeadingBlendDecelFraction = 0.5;
    /** Blending back to the path's heading is done when within this angle of it, rad. */
    private static final double kHeadingBlendDoneAngle = Math.toRadians(0.25);
    /** ... and this close to the path's own turn rate, rad/s. */
    private static final double kHeadingBlendDoneRate = Math.toRadians(5.0);
    /** Time constant of the filter on the override heading's rate of change, s. */
    private static final double kOverrideRateTimeConstant = 0.1;
    /**
     * An override heading change in one loop of more than this many times what the robot can turn
     * in a loop (max angular velocity x dt) is a jump (e.g. switching to another target), not a
     * turn rate: it is left to the catch-up, not fed into the override's rate.
     */
    private static final double kOverrideJumpFactor = 2.0;
    /** Used when the path's angular limits are missing or not usable. */
    private static final double kDefaultMaxAngularVelocity = Math.toRadians(540.0);
    private static final double kDefaultMaxAngularAccel = Math.toRadians(720.0);

    private final double m_maxAngularVelocity;
    private final double m_maxAngularAccel;

    // Heading target state
    private Rotation2d m_headingTarget;         // what the rotation controller tracks this loop
    private double m_headingRate;               // its rate of change (turn-rate feedforward), rad/s
    private double m_catchUpRate;               // while blending: the part of m_headingRate closing the gap, rad/s
    private double m_lastWantedRate;            // last loop's wanted-heading rate, rad/s
    private boolean m_lastOverrideActive;       // whether last loop's wanted heading was an override
    private Rotation2d m_finalHeading;          // what the heading should end up at (finish check)
    private boolean m_blending;                 // true while an override is active or being left
    private boolean m_overrideActive;
    private Rotation2d m_lastOverride;          // last loop's override heading, for its rate
    private double m_overrideRate;              // filtered rate of change of the override, rad/s
    private Rotation2d m_pathHeading = new Rotation2d();

    // Telemetry
    private double m_crossTrackError;
    private Pose2d m_targetPose = new Pose2d();
    private PathPlannerTrajectoryState m_targetState;

    /**
     * Creates a follower whose heading overrides blend at the default angular limits (540 deg/s,
     * 720 deg/s²). Prefer the constructor taking the path's angular limits.
     *
     * @param trajectory      the trajectory to follow (already flipped for the alliance if needed)
     * @param goalEndVelocity the path's goal end velocity; if not ~0 the robot drives through the
     *                        end instead of stopping on it (for chaining paths)
     * @param config          tuning parameters
     */
    public PositionPathFollower(PathPlannerTrajectory trajectory, double goalEndVelocity, Config config) {
        this(trajectory, goalEndVelocity, config, kDefaultMaxAngularVelocity, kDefaultMaxAngularAccel);
    }

    /**
     * @param trajectory         the trajectory to follow (already flipped for the alliance if needed)
     * @param goalEndVelocity    the path's goal end velocity; if not ~0 the robot drives through
     *                           the end instead of stopping on it (for chaining paths)
     * @param config             tuning parameters
     * @param maxAngularVelocity the path's max angular velocity, rad/s: the fastest the heading
     *                           target moves when entering or leaving a heading override
     * @param maxAngularAccel    the path's max angular acceleration, rad/s²
     */
    public PositionPathFollower(
            PathPlannerTrajectory trajectory,
            double goalEndVelocity,
            Config config,
            double maxAngularVelocity,
            double maxAngularAccel) {
        m_trajectory = trajectory;
        m_states = trajectory.getStates();
        m_goalEndVelocity = goalEndVelocity;
        m_config = config;
        m_maxAngularVelocity = Double.isFinite(maxAngularVelocity) && maxAngularVelocity > 0.0
            ? maxAngularVelocity : kDefaultMaxAngularVelocity;
        m_maxAngularAccel = Double.isFinite(maxAngularAccel) && maxAngularAccel > 0.0
            ? maxAngularAccel : kDefaultMaxAngularAccel;

        m_cumulativeDistance = new double[m_states.size()];
        for (int i = 1; i < m_states.size(); i++) {
            m_cumulativeDistance[i] = m_cumulativeDistance[i - 1]
                + translation(i - 1).getDistance(translation(i));
        }
        m_totalDistance = m_cumulativeDistance[m_states.size() - 1];
        double maxSpeed = 0.0;
        for (PathPlannerTrajectoryState state : m_states) {
            maxSpeed = Math.max(maxSpeed, state.linearVelocity);
        }
        m_maxPathSpeed = maxSpeed > 0.0 ? maxSpeed : 1.0;
        m_rotationScaleSpeed = Math.max(kRotationScaleSpeedFraction * m_maxPathSpeed, kMinRotationScaleSpeed);
        reset(new Translation2d());
    }

    /**
     * Starts following from the beginning of the path.
     *
     * @param currentFieldVelocity the robot's current field-relative velocity, so the rate limiter
     *                             starts from what the robot is actually doing
     */
    public void reset(Translation2d currentFieldVelocity) {
        m_segment = 0;
        m_segmentFraction = 0.0;
        m_progressTime = 0.0;
        m_inEndZone = false;
        m_finished = false;
        m_finishReason = FinishReason.NONE;
        m_lastCommand = currentFieldVelocity;
        m_lastPlanned = null;
        m_stallHistory.clear();
        m_time = 0.0;
        m_settleStartTime = Double.NaN;
        m_stalled = false;
        m_lastPosition = null;
        m_crossTrackError = 0.0;
        m_headingTarget = null;
        m_headingRate = 0.0;
        m_catchUpRate = 0.0;
        m_lastWantedRate = 0.0;
        m_lastOverrideActive = false;
        m_finalHeading = null;
        m_blending = false;
        m_overrideActive = false;
        m_lastOverride = null;
        m_overrideRate = 0.0;
    }

    /**
     * Computes the field-relative velocity command without the robot's measured velocity: the
     * finish check then uses only the commanded speed. Prefer
     * {@link #calculate(Pose2d, Translation2d, double)}.
     *
     * @param pose current robot pose (field frame)
     * @param dt   loop period, s
     * @return field-relative velocity to command
     */
    public ChassisVelocities calculate(Pose2d pose, double dt) {
        return calculate(pose, null, dt);
    }

    /**
     * Computes the field-relative velocity command. Call once per loop.
     *
     * @param pose                  current robot pose (field frame)
     * @param measuredFieldVelocity the robot's measured field-relative velocity, m/s; the path only
     *                              finishes within tolerance once this is at or below finishedSpeed
     *                              (null = don't check the measured speed)
     * @param dt                    loop period, s
     * @return field-relative velocity to command
     */
    public ChassisVelocities calculate(Pose2d pose, Translation2d measuredFieldVelocity, double dt) {
        return calculate(pose, measuredFieldVelocity, dt, null);
    }

    /**
     * Computes the field-relative velocity command, with an optional heading override. Call once
     * per loop. This is where the magic happens!
     *
     * @param pose                  current robot pose (field frame)
     * @param measuredFieldVelocity the robot's measured field-relative velocity, m/s; the path only
     *                              finishes within tolerance once this is at or below finishedSpeed
     *                              (null = don't check the measured speed)
     * @param dt                    loop period, s
     * @param headingSource         supplies a heading override each loop (null = always follow
     *                              the path's heading)
     * @return field-relative velocity to command
     */
    public ChassisVelocities calculate(
            Pose2d pose, Translation2d measuredFieldVelocity, double dt, HeadingSource headingSource) {
        /*
         * Strategy. Everything the path says (speed, direction, heading) is looked up by where the
         * robot is along the path, not by how much time has passed. Each loop:
         *
         * 1. Progress: find the point on the path nearest the robot, searching only a short way
         *    forward (updateProgress). This gives the distance along the path, the distance still
         *    to go, the trajectory time at that point, and the cross-track error (how far the robot
         *    is to the left or right of the path).
         *
         * 2. Look up the trajectory at that point, and a little ahead of it: "here" for the speed
         *    and heading, "speedAhead" so the robot gets moving from rest, and "directionAhead" so
         *    it starts turning into curves slightly early.
         *
         * 3. Translation, in one of two modes:
         *    - Along the path (most of the time): move in the path's direction at the profile's
         *      speed (the higher of here and a little ahead, so it never brakes early), but never
         *      faster than it can still stop from in the distance left (brakingDecel). Add a
         *      sideways correction proportional to the cross-track error to pull back onto the
         *      path. If progress has stalled (the robot is blocked), push gently at stallSpeed.
         *    - End zone (paths that stop, once close to the end): ignore the path and drive
         *      straight at the end point, slowing as it gets close (endTranslationKp, braking), so
         *      the robot settles exactly on it.
         *
         * 4. Smooth the command: the change the path itself plans from one loop to the next
         *    (speeding up, slowing down, turning through corners) passes straight through; any
         *    other change (corrections, recovering from a bump, the end-zone hand-off) is limited
         *    to maxAccel so the robot never lurches.
         *
         * 5. Rotation: aim for the path's heading at the progress point (the final heading in the
         *    end zone), or a heading override's heading, blended in and out smoothly. The turn rate
         *    is the target heading's own rate of change (feedforward) plus rotationKp times the
         *    heading error.
         *
         * 6. Finished? A path that stops is done when, in the end zone, the robot is within
         *    positionTolerance and rotationTolerance and both the command and the robot have
         *    slowed below finishedSpeed (TOLERANCE), or after it has been within settleTolerance
         *    for settleTime (SETTLE_TIMEOUT). A path that drives through its end is done when
         *    progress reaches the end. (The path timeout is handled by PathRun.)
         *
         * The return is a field-relative velocity; PathRun converts it to robot-relative and sends
         * it to the drivetrain.
         */
        m_time += dt;
        Translation2d position = pose.getTranslation();

        /* 
         * Find the closest point on the path to the current robot position. This function updates m_segment,
         *    m_segmentFraction, m_crossTrackError, m_progressTime, and m_lastPosition
         */
        updateProgress(position);   

        // Compute the distance along the path that is closest to the current robot position
        double progress = m_cumulativeDistance[m_segment] + m_segmentFraction * segmentLength(m_segment);
        double remaining = m_totalDistance - progress;  // Total distance remaining on the path

        /*
         * Compute trajectory states at the progress point and a little ahead of it
         *
         * here - The state which is closest to the current robot's position
         * speedAhead - The state we will use to determine the speed for the robot (note that speedLookahead needs to be greater than zero but we do not enforce this)
         * directionAhead - The state we will use to determine the direction the robot should move
         * end - The state for the end of the path
         */

        PathPlannerTrajectoryState here = m_trajectory.sample(m_progressTime);
        m_targetState = here;
        PathPlannerTrajectoryState speedAhead = m_trajectory.sample(m_progressTime + m_config.speedLookahead());
        PathPlannerTrajectoryState directionAhead = m_config.directionLookahead() > 0.0
            ? m_trajectory.sample(m_progressTime + m_config.directionLookahead())
            : here;
        PathPlannerTrajectoryState end = m_states.get(m_states.size() - 1);
        boolean stopAtEnd = Math.abs(m_goalEndVelocity) < 0.1;

        Translation2d desired;
        Translation2d planned = null; // the path's own velocity (along the path, no corrections)
        // Enter the end zone when close to the end, or when the lookahead reaches past the end of
        // the trajectory. In the second case the lookahead speed would drop to zero and could stall
        // the robot short of the end zone, so drive-to-pose must take over.
        boolean lookaheadPastEnd =
            m_progressTime + m_config.speedLookahead() >= m_trajectory.getTotalTimeSeconds();
        if (stopAtEnd && (m_inEndZone || remaining <= m_config.endZoneDistance() || lookaheadPastEnd)) {
            // End zone: drive straight to the final point, slowing so we can stop in time.
            if (!m_inEndZone) {
                m_inEndZone = true;
                m_stallHistory.clear(); // distance to go is now measured straight to the end point
            }
            Translation2d error = end.pose.getTranslation().minus(position);
            double distance = error.getNorm();
            // Never faster than the path itself goes. If the robot is far from the end point (it was
            // knocked well away near the end), only at the sideways recovery speed: drive-to-pose
            // goes straight there, ignoring the path, so it should be slow.
            double maxSpeed = distance > kMaxEndZoneSpeedDistance
                ? Math.min(m_maxPathSpeed, m_config.maxCrossTrackSpeed())
                : m_maxPathSpeed;
            double speed = Math.min(
                Math.min(m_config.endTranslationKp() * distance, maxSpeed),
                Math.sqrt(2.0 * m_config.brakingDecel() * distance));
            // Stalled short of the end (not just settling): push gently.
            m_stalled = updateStall(distance, distance > m_config.settleTolerance());
            if (m_stalled) {
                speed = Math.min(speed, m_config.stallSpeed());
            }
            desired = distance > 1e-6 ? error.times(speed / distance) : new Translation2d();
            m_targetPose = end.pose;
        } else {
            // Along the path at the profiled speed, plus sideways correction.
            // The lookahead speed is used only when it is higher (accelerating), so the robot
            // gets moving from rest but brakes on schedule instead of early while decelerating.
            double speed = Math.max(here.linearVelocity, speedAhead.linearVelocity);
            // Never faster than we can slow down from (to the goal end velocity) in the distance
            // left, so the robot stops at the end even if the profile brakes harder than it can.
            double brakingSpeed = Math.sqrt(
                m_goalEndVelocity * m_goalEndVelocity + 2.0 * m_config.brakingDecel() * Math.max(remaining, 0.0));
            speed = Math.min(speed, brakingSpeed);
            Rotation2d direction = directionAhead.heading;
            Translation2d along = new Translation2d(speed, direction);
            
            // Stalled (blocked): push gently instead of at full speed. The uncapped speed stays the
            // "planned" velocity, so when the robot breaks free the speed comes back gradually
            // (at maxAccel) instead of jumping back up at once.
            m_stalled = updateStall(remaining, speed > m_config.stallSpeed());
            Translation2d alongCommand = m_stalled ? new Translation2d(m_config.stallSpeed(), direction) : along;

            // If the robot is to the left or right of the path (crossTrackError, + = left), bend its
            // direction slightly back toward the path by adding a sideways velocity, at right angles to
            // the path, proportional to the error (crossTrackKp) and capped at maxCrossTrackSpeed.
            Translation2d leftNormal = new Translation2d(1.0, segmentDirection(m_segment).plus(Rotation2d.CCW_90DEG));
            double correction = Math.clamp(
                -m_config.crossTrackKp() * m_crossTrackError,
                -m_config.maxCrossTrackSpeed(), m_config.maxCrossTrackSpeed());
            desired = alongCommand.plus(leftNormal.times(correction));
            
            // "planned" is the path's own velocity without this correction, so the rate limiter below
            // smooths the correction but lets the path's own changes through.
            planned = along;
            m_targetPose = here.pose;
        }

        // Rate limit the change in commanded velocity, except for the change the path itself
        // plans (speeding up, slowing down, turning through curves): that passes straight
        // through, so curves are followed at the speed the profile planned. Only the unplanned
        // part (cross-track corrections, recovery after a bump, the end-zone hand-off) is limited
        // to maxAccel, so those never lurch.
        //
        // plannedDelta is the path's own change since last loop. It is capped at kMaxPlannedAccel
        // (25 m/s², about 2.5 g, far more than a robot's wheels can grip) only to guard against a
        // glitch: a sudden jump in the planned velocity, e.g. from a sharp corner in the path or
        // progress jumping after a bump, would otherwise go straight to the drivetrain. Anything
        // above the cap is not lost; it becomes part of the unplanned change and is limited to
        // maxAccel with the rest. In the end zone (no planned velocity) and on the first loop, the
        // whole change is limited to maxAccel.
        Translation2d plannedDelta = new Translation2d();
        if (planned != null && m_lastPlanned != null) {
            plannedDelta = planned.minus(m_lastPlanned);
            double maxPlannedDelta = kMaxPlannedAccel * dt;
            if (plannedDelta.getNorm() > maxPlannedDelta) {
                plannedDelta = plannedDelta.times(maxPlannedDelta / plannedDelta.getNorm());
            }
        }

        // expected = last loop's command carried forward by the path's own change; delta = everything
        // else (changes in the corrections, the stall cap, the end-zone hand-off). Only delta is limited,
        // to maxAccel * dt, so the command moves toward desired by at most that much per loop.        
        m_lastPlanned = planned;
        Translation2d expected = m_lastCommand.plus(plannedDelta);
        Translation2d delta = desired.minus(expected);
        double maxDelta = m_config.maxAccel() * dt;
        if (delta.getNorm() > maxDelta) {
            delta = delta.times(maxDelta / delta.getNorm());
        }
        m_lastCommand = expected.plus(delta);

        // Rotation: follow the path's holonomic rotation at the progress point, unless a heading
        // override takes over.
        Rotation2d pathRotation = m_inEndZone ? end.pose.getRotation() : here.pose.getRotation();
        double pathRate = m_inEndZone ? 0.0 : here.fieldSpeeds.omega * rotationRateScale(here);
        m_pathHeading = pathRotation;
        Rotation2d override = headingSource != null
            ? headingSource.targetHeading(progress, remaining, pathRotation)
            : null;
        updateHeadingTarget(pathRotation, pathRate, override, dt);
        m_targetPose = new Pose2d(m_targetPose.getTranslation(), m_headingTarget);
        double rotationError = m_headingTarget.minus(pose.getRotation()).getRadians();
        double omega = m_headingRate + m_config.rotationKp() * rotationError;
        // The finish check compares with the heading the robot should end at (the override's, if
        // one is active), not the blended target, which may still be on its way there.
        double finalRotationError = m_finalHeading.minus(pose.getRotation()).getRadians();

        // Finished?
        if (stopAtEnd) {
            double endError = end.pose.getTranslation().getDistance(position);
            // Both the command and the robot itself must have slowed down: on a drivetrain that
            // lags its command, the command can reach zero while the robot is still moving.
            boolean slowEnough = m_lastCommand.getNorm() <= m_config.finishedSpeed()
                && (measuredFieldVelocity == null
                    || measuredFieldVelocity.getNorm() <= m_config.finishedSpeed());
            boolean withinTolerance = m_inEndZone
                && endError <= m_config.positionTolerance()
                && Math.abs(finalRotationError) <= m_config.rotationTolerance()
                && slowEnough;
            // The settle timer runs while the robot is within settleTolerance of the end.
            if (m_inEndZone && endError <= m_config.settleTolerance()) {
                if (Double.isNaN(m_settleStartTime)) {
                    m_settleStartTime = m_time;
                }
            } else {
                m_settleStartTime = Double.NaN;
            }
            boolean settled = !Double.isNaN(m_settleStartTime)
                && m_time - m_settleStartTime >= m_config.settleTime();
            if (withinTolerance) {
                finish(FinishReason.TOLERANCE);
            } else if (settled) {
                finish(FinishReason.SETTLE_TIMEOUT);
            }
        } else if (remaining <= 0.02) {
            finish(FinishReason.TOLERANCE);
        }

        return new ChassisVelocities(m_lastCommand.getX(), m_lastCommand.getY(), omega);
    }

    /**
     * How much faster (or slower) than planned the robot is being commanded to move along the path
     * at the progress point. The target heading is looked up by position, so it changes at the
     * planned turn rate times this ratio; scaling the turn-rate feedforward by it keeps the robot on
     * the heading instead of chasing it. Near zero speed (starting from rest, spinning in place)
     * both speeds are small and m_rotationScaleSpeed pulls the ratio toward 1, so the plain planned
     * turn rate is used there. Stalled, the command is capped at stallSpeed, so the feedforward is
     * scaled down the same way (to about 0 with stallSpeed 0). The commanded speed is used rather
     * than the measured one, which is noisier and not always available.
     */
    private double rotationRateScale(PathPlannerTrajectoryState here) {
        // Compute the part of the velocity command that points along the path's direction at the
        // progress point (here); a backward component counts as 0
        double commandedAlong = Math.max(
            m_lastCommand.getX() * here.heading.getCos() + m_lastCommand.getY() * here.heading.getSin(), 0.0);

        // Scale the rotation rate by how much faster or slower the robot is commanded to move than the path planned.
        // m_rotationScaleSpeed (7% of the path's top speed) is added to both speeds so the ratio tends
        // to 1 (use the planned rate) when both are near 0, e.g. at the start, at the end, or turning in
        // place; the result is capped at kMaxRotationScale.
        double scale = (commandedAlong + m_rotationScaleSpeed) / (here.linearVelocity + m_rotationScaleSpeed);
        return Math.clamp(scale, 0.0, kMaxRotationScale);
    }

    /**
     * Works out this loop's heading target and how fast it is moving.
     * <p>
     * Outputs (member variables, read after the call):
     * <ul>
     *   <li>{@code m_headingTarget} - the heading the rotation controller tracks this loop: the
     *       error that rotationKp acts on is measured from it. Also shown as the target robot's
     *       heading (logged as target_rot_deg).</li>
     *   <li>{@code m_headingRate} - the target's rate of change, rad/s: the turn-rate feedforward
     *       added to the rotation command.</li>
     *   <li>{@code m_finalHeading} - the heading the robot should end up at (the override's while
     *       one is active, else the path's), used by the finish check instead of the target,
     *       which may still be on its way there.</li>
     *   <li>{@code m_overrideActive} - true while an override is active this loop (read through
     *       isHeadingOverridden(), for the log's heading_override column).</li>
     * </ul>
     * The other member variables it sets (m_blending, m_catchUpRate, m_lastWantedRate,
     * m_lastOverrideActive, m_lastOverride, m_overrideRate) are only its own memory from one loop
     * to the next.
     * <p>
     * With no override, and not blending, the target is just the path's heading and rate, exactly
     * as without overrides. Otherwise the target is moved toward the wanted heading (the override,
     * or the path's heading once the override has ended) within the path's angular limits; once it
     * has caught up with the path's heading again, blending stops.
     *
     * @param pathRotation the path's heading at the progress point
     * @param pathRate     the path's turn-rate feedforward, rad/s
     * @param override     the override heading, or null for none
     * @param dt           loop period, s
     */    
    private void updateHeadingTarget(Rotation2d pathRotation, double pathRate, Rotation2d override, double dt) {
        /*
         * Why not just aim at the path's heading (or the override's) directly? Two reasons:
         * 1. Feedforward: the heading controller is proportional (rotationKp x error), so with a
         *    moving target it settles behind by about (target's turn rate / rotationKp). Using the
         *    wanted heading's own rate of change as a feedforward turn rate removes that lag.
         * 2. Smooth hand-offs: when an override starts or ends, the wanted heading can jump by a
         *    large angle; aiming at it directly would command a sudden full-speed spin. Instead the
         *    target is moved there within the path's max angular velocity and acceleration.
         */
        Rotation2d wanted;
        double wantedRate;
        if (override != null) {
            // The override's own rate of change, filtered: a moving target (e.g. aiming while
            // driving) gets a matching feedforward.
            if (m_lastOverride != null && dt > 0.0) {
                double step = override.minus(m_lastOverride).getRadians();  // How far the override heading moved since the last loop
                // A jump (more than the robot could turn in a loop or two) is not a turn rate: as a
                // rate it would step the turn command to full speed in one loop, past the
                // acceleration limit. Keep the previous rate and let the catch-up close the gap.
                if (Math.abs(step) <= kOverrideJumpFactor * m_maxAngularVelocity * dt) {
                    double rawRate = step / dt;
                    // Smooth the rate: a running average over roughly the last kOverrideRateTimeConstant
                    // (0.1 s, about 5 loops), weighted toward recent loops, so pose noise or a stale pose
                    // doesn't make the feedforward jitter.
                    m_overrideRate += (rawRate - m_overrideRate) * Math.min(1.0, dt / kOverrideRateTimeConstant);
                    m_overrideRate = Math.clamp(m_overrideRate, -m_maxAngularVelocity, m_maxAngularVelocity);
                }
            }
            m_lastOverride = override;
            wanted = override;
            wantedRate = m_overrideRate;
        } else {
            m_lastOverride = null;
            m_overrideRate = 0.0;
            wanted = pathRotation;
            wantedRate = pathRate;
        }
        m_overrideActive = override != null;
        m_finalHeading = wanted;

        if (!m_blending) {
            if (override == null) {
                // There is no override at this time so just return the path data
                m_headingTarget = pathRotation;
                m_headingRate = pathRate;
                m_lastWantedRate = pathRate;
                m_lastOverrideActive = false;
                return;
            }
            // An override starts: blend from the path's heading target and rate.
            m_blending = true;
            m_headingTarget = pathRotation;
            m_headingRate = pathRate;
            m_catchUpRate = 0.0;
        }

        // The target's turn rate is the wanted heading's own rate (the path's planned rate, or a
        // moving override's rate) plus a catch-up rate that closes the gap. Only the catch-up rate
        // is limited to the path's angular acceleration; the wanted heading's own rate passes
        // straight through, like the path's planned changes in translation. Otherwise, blending back
        // onto a path that is itself turning fast, the target builds up the path's turn rate and
        // cannot shed it when the path's turn stops, and overshoots (it overshot a 180 degree path
        // turn by about 25 degrees). When what is wanted switches (an override starts or ends), the
        // catch-up rate takes up the difference between the two rates, so the total doesn't jump.
        if ((override != null) != m_lastOverrideActive) {
            m_catchUpRate += m_lastWantedRate - wantedRate;
        }
        m_lastWantedRate = wantedRate;
        m_lastOverrideActive = override != null;

        // The gap between the heading target we are tracking and the heading we want it to reach:
        // while an override is active, the override's heading; after it ends, the path's heading,
        // until the target has caught up with it. Signed and between -180 and +180 degrees, so the
        // target always turns the short way round.
        double gap = wanted.minus(m_headingTarget).getRadians();
        double catchUpCommand = Math.signum(gap) * Math.min(
            Math.min(kHeadingBlendGain * Math.abs(gap),
                Math.sqrt(2.0 * kHeadingBlendDecelFraction * m_maxAngularAccel * Math.abs(gap))),
            m_maxAngularVelocity);
        double maxRateStep = m_maxAngularAccel * dt;
        m_catchUpRate += Math.clamp(catchUpCommand - m_catchUpRate, -maxRateStep, maxRateStep);
        m_headingRate = Math.clamp(wantedRate + m_catchUpRate, -m_maxAngularVelocity, m_maxAngularVelocity);
        m_headingTarget = m_headingTarget.plus(Rotation2d.fromRadians(m_headingRate * dt));

        // Back on the path's heading: stop blending.
        if (override == null
                && Math.abs(pathRotation.minus(m_headingTarget).getRadians()) <= kHeadingBlendDoneAngle
                && Math.abs(m_catchUpRate) <= kHeadingBlendDoneRate) {
            m_blending = false;
            m_headingTarget = pathRotation;
            m_headingRate = pathRate;
        }
    }

    /** True while a heading override is active (its zone is returning a heading). */
    public boolean isHeadingOverridden() {
        return m_overrideActive;
    }

    /** The heading the path itself wants at the progress point (before any override). */
    public Rotation2d getPathHeading() {
        return m_pathHeading;
    }

    /** True once the path has ended (see {@link #getFinishReason()} for why). */
    public boolean isFinished() {
        return m_finished;
    }

    /** Why the path ended, or {@link FinishReason#NONE} while still running. */
    public FinishReason getFinishReason() {
        return m_finishReason;
    }

    /** Ends the path because pathTimeout ran out (called by the command running the follower). */
    public void endTimedOut() {
        finish(FinishReason.PATH_TIMEOUT);
    }

    /** True while progress toward the end has stalled (e.g. the robot is blocked). */
    public boolean isStalled() {
        return m_stalled;
    }

    private void finish(FinishReason reason) {
        if (!m_finished) {
            m_finished = true;
            m_finishReason = reason;
        }
    }

    /**
     * Records the distance still to go and returns true if it has shrunk by less than
     * stallDistance over the last stallTime.
     *
     * @param distanceToGo  distance left along the path (or straight to the end in the end zone), m
     * @param wantsToMove   false when the follower isn't trying to move fast enough for a stall to
     *                      matter; never stalled then
     */
    private boolean updateStall(double distanceToGo, boolean wantsToMove) {
        m_stallHistory.addLast(new double[] {m_time, distanceToGo});
        // Keep one sample at or before the start of the window, drop anything older.
        while (m_stallHistory.size() > 1) {
            Iterator<double[]> it = m_stallHistory.iterator();
            it.next();
            if (it.next()[0] <= m_time - m_config.stallTime()) {
                m_stallHistory.removeFirst();
            } else {
                break;
            }
        }
        double[] oldest = m_stallHistory.peekFirst();
        boolean fullWindow = m_time - oldest[0] >= m_config.stallTime();
        return wantsToMove && fullWindow && oldest[1] - distanceToGo < m_config.stallDistance();
    }

    /** Signed distance from the path, m (positive = robot is left of the path). */
    public double getCrossTrackError() {
        return m_crossTrackError;
    }

    /** Fraction of the path's length completed, 0 to 1. */
    public double getProgressFraction() {
        if (m_totalDistance <= 0) {
            return 1.0;
        }
        return (m_cumulativeDistance[m_segment] + m_segmentFraction * segmentLength(m_segment)) / m_totalDistance;
    }

    /** Distance along the path to the robot's progress point, m. */
    public double getProgressDistance() {
        return m_cumulativeDistance[m_segment] + m_segmentFraction * segmentLength(m_segment);
    }

    /** Trajectory time at the robot's progress point; use this to trigger time-based events. */
    public double getProgressTime() {
        return m_progressTime;
    }

    /** The trajectory state at the robot's progress point (speed, velocity, rotation). */
    public PathPlannerTrajectoryState getTargetState() {
        return m_targetState != null ? m_targetState : m_states.get(0);
    }

    /** True once the drive-to-pose end zone has taken over. */
    public boolean isInEndZone() {
        return m_inEndZone;
    }

    /**
     * The target pose: the progress point on the path (the end point in the end zone), with the
     * heading being tracked this loop (an override's, or blending, when one applies).
     */
    public Pose2d getTargetPose() {
        return m_targetPose;
    }

    /** Finds the closest point on the path, searching forward from the current progress only. */
    private void updateProgress(Translation2d position) {
        /*
         * Strategy. The trajectory is a list of points about 20 cm apart; each pair of
         * neighbouring points is a short straight segment. The robot's progress is kept as
         * "segment m_segment, fraction m_segmentFraction of the way along it".
         *
         * 1. Search window: start at the current progress point and look forward only, at most
         *    2 x (how far the robot moved since the last loop) + kProgressMargin, and never more
         *    than searchDistance. Looking forward only stops progress jumping to another part of a
         *    path that crosses or doubles back on itself; tying the window to the robot's own
         *    movement stops progress racing ahead of a robot that has been knocked off the path
         *    (the factor of 2 allows for the inside of a curve, where the nearest point moves
         *    faster than the robot).
         *
         * 2. For each segment that starts inside the window, find the point on it nearest the robot
         *    by dropping a perpendicular from the robot onto it (t = 0 at its start, 1 at its end,
         *    clamped to the segment). On the current segment, t may not go backward; on any
         *    segment, it may not go past the end of the window.
         *
         * 3. Keep the segment and t whose point is nearest the robot. That becomes the new
         *    progress, and its distance from the robot, signed (+ = robot left of the direction of
         *    travel), is the cross-track error.
         *
         * 4. Interpolate the trajectory time at the new progress point between the segment's two
         *    states; the speed profile and heading (and, in command2, the event markers) are looked
         *    up by that time.
         * 
         * Outputs (fields set by this function):
         *
         * m_segment          - the segment containing the nearest point found (nearest within the
         *                      forward search window, not necessarily the nearest anywhere on the
         *                      path).
         *
         * m_segmentFraction  - how far along that segment the nearest point is, from 0 (the
         *                      segment's start) to 1 (its end).
         *
         * m_crossTrackError  - the robot's sideways distance from the path, in meters. Signed:
         *                      positive when the robot is to the left of the path (looking along
         *                      the direction of travel), negative to the right. Only the part of
         *                      the offset perpendicular to the segment is counted, so it stays
         *                      correct even when the nearest point is limited to a segment's end
         *                      or the edge of the search window.
         *
         * m_progressTime     - the trajectory time at the progress point, in seconds from the
         *                      start of the path: when the time-based plan would have had the robot
         *                      at this spot. Interpolated between the segment's two trajectory
         *                      states; every lookup into the trajectory (speed, heading, turn rate,
         *                      the lookahead samples, and in command2 the event markers) uses it.
         *
         * m_lastPosition     - the robot's position this loop, saved so the next call can work out
         *                      how far the robot moved and size its search window.
         * 
         */
        int lastSegment = m_states.size() - 2;
        if (lastSegment < 0) {
            // Single-state trajectory: nothing to follow but the end point.
            m_segment = 0;
            m_segmentFraction = 0.0;
            m_inEndZone = true;
            return;
        }

        double startDistance = m_cumulativeDistance[m_segment];
        double currentProgress = startDistance + m_segmentFraction * segmentLength(m_segment);
        double travel = m_lastPosition != null ? m_lastPosition.getDistance(position) : 0.0;
        m_lastPosition = position;
        double maxProgress = currentProgress + Math.min(2.0 * travel + kProgressMargin, m_config.searchDistance());
        double bestDistance = Double.POSITIVE_INFINITY;
        int bestSegment = m_segment;
        double bestFraction = m_segmentFraction;
        double bestSigned = 0.0;

        for (int i = m_segment; i <= lastSegment; i++) {
            if (m_cumulativeDistance[i] > maxProgress) {
                break;
            }
            Translation2d a = translation(i);
            Translation2d b = translation(i + 1);
            double length = segmentLength(i);
            double t;
            if (length < 1e-6) {
                t = 0.0;        // Prevents divide by zero
            } else {
                /*
                 * a and b are the two ends of one segment of the path (the loop checks every segment
                 * in the search window and keeps whichever has the nearest point). Consider two vectors:
                 */
                Translation2d ab = b.minus(a);          // from the start of the segment to its end
                Translation2d ap = position.minus(a);   // from the start of the segment to the robot

                /*
                 * We want the point Q on the line through a and b that is closest to the robot's
                 * position p. It is where a line from p, perpendicular to ab, meets that line:
                 *
                 *                     p
                 *                   / |
                 *                  /  |
                 *                 /   |
                 *                / θ  |
                 *              a/_____|___________b
                 *                     Q
                 *
                 * The dot product of ap and ab is
                 *
                 *  ap · ab = |ap| * |ab| * cos(θ)
                 *
                 * Dividing by |ab| gives
                 *
                 *  (ap · ab) / |ab| = |ap| * cos(θ)
                 *
                 * and since a, Q and p form a right triangle, |aQ| = |ap| * cos(θ), so
                 *
                 *  |aQ| = (ap · ab) / |ab|
                 *
                 * That is a distance, in meters. Dividing by |ab| a second time makes it a
                 * dimensionless fraction of the segment's length:
                 *
                 *  t = |aQ| / |ab| = (ap · ab) / (|ab| * |ab|)
                 *
                 * t = 0 means Q is at a, t = 1 means Q is at b, t = 0.5 halfway between. If the
                 * perpendicular from p lands outside the segment, t is below 0 (before a) or above 1
                 * (past b), and the nearest point of this segment is then the end itself, so we
                 * clamp t to the range 0 to 1.
                 *
                 * In the code, ap · ab is written out with coordinates,
                 * ap.x * ab.x + ap.y * ab.y, and |ab| * |ab| is length * length, so we never
                 * need to work out the angle θ.
                 */
                t = Math.clamp((ap.getX() * ab.getX() + ap.getY() * ab.getY()) / (length * length), 0.0, 1.0);
            }
            // Never move backward within the current segment, nor past the progress limit.
            if (i == m_segment) {
                t = Math.max(t, m_segmentFraction);
            }
            if (length >= 1e-6) {
                t = Math.min(t, Math.max((maxProgress - m_cumulativeDistance[i]) / length, 0.0));
            }
            Translation2d closest = a.interpolate(b, t);
            double distance = closest.getDistance(position);
            if (distance < bestDistance) {
                bestDistance = distance;
                bestSegment = i;
                bestFraction = t;
                // Signed: positive when the robot is to the left of the direction of travel.
                Translation2d dir = length < 1e-6 ? new Translation2d(1.0, segmentDirection(i)) : b.minus(a).div(length);
                Translation2d offset = position.minus(closest);
                bestSigned = dir.getX() * offset.getY() - dir.getY() * offset.getX();
            }
        }

        m_segment = bestSegment;
        m_segmentFraction = bestFraction;
        m_crossTrackError = bestSigned;
        double t0 = m_states.get(m_segment).timeSeconds;
        double t1 = m_states.get(m_segment + 1).timeSeconds;
        m_progressTime = t0 + (t1 - t0) * m_segmentFraction;
    }

    private Translation2d translation(int index) {
        return m_states.get(index).pose.getTranslation();
    }

    private double segmentLength(int index) {
        if (index + 1 >= m_states.size()) {
            return 0.0;
        }
        return m_cumulativeDistance[index + 1] - m_cumulativeDistance[index];
    }

    /** Direction of travel along a segment (falls back to the trajectory heading for zero-length segments). */
    private Rotation2d segmentDirection(int index) {
        if (index + 1 < m_states.size()) {
            Translation2d d = translation(index + 1).minus(translation(index));
            if (d.getNorm() > 1e-6) {
                return d.getAngle().orElse(m_states.get(index).heading);
            }
        }
        return m_states.get(index).heading;
    }
}
