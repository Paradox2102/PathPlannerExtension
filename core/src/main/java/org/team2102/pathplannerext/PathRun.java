package org.team2102.pathplannerext;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Optional;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;

/**
 * One run of a path with {@link PositionPathFollower}: everything a path-following command does,
 * without depending on a command framework. The command2 and command3 commands are thin wrappers
 * around it:
 * <ol>
 *   <li>{@link #start()} when the command starts: flips the path for the red alliance, generates
 *       the trajectory, and checks the robot is near the path's start. If it isn't, it reports an
 *       error and returns false; the command should then {@link #holdStill()} every loop and never
 *       finish, so the rest of the auto doesn't run either and the drivers decide.</li>
 *   <li>{@link #openLog(List)} once, with a line describing each event marker (optional; does
 *       nothing unless logging is on).</li>
 *   <li>{@link #update()} every loop until {@link #isFinished()}, running event markers from
 *       {@link #getProgressDistance()} or {@link #getProgressTime()} as it goes.</li>
 *   <li>{@link #end(boolean)} when the command ends or is cancelled.</li>
 * </ol>
 * Also handles the path timeout, the CSV log, the NetworkTables outputs, the Driver Station
 * warning when a path doesn't end within tolerance, and heading overrides: event-marker zones whose
 * names are registered with {@link HeadingOverrides} take over the robot's heading while the robot
 * is inside them.
 */
public final class PathRun {
    /** The robot loop period, s. */
    public static final double kLoopPeriod = 0.020;

    /**
     * An event-marker zone on the path, as drawn in the GUI. Zones whose names are registered with
     * {@link HeadingOverrides} override the heading; others are ignored here (their commands and
     * triggers are run by the path command as usual).
     *
     * @param name          the zone's name
     * @param startPosition where the zone starts, waypoint-relative (1.5 = halfway between
     *                      waypoints 1 and 2)
     * @param endPosition   where it ends, waypoint-relative
     */
    public record Zone(String name, double startPosition, double endPosition) {}

    /** A zone with a heading override, placed along the path for this run. */
    private static final class OverrideZone {
        final String name;
        final double start;              // distance along the path, m
        final double end;                // m; infinite if the zone reaches the end of the path
        final HeadingOverride override;
        boolean failed;                  // the override threw: ignore it for the rest of the run

        OverrideZone(String name, double start, double end, HeadingOverride override) {
            this.name = name;
            this.start = start;
            this.end = end;
            this.override = override;
        }

        boolean contains(double distance) {
            return distance >= start && distance <= end;
        }
    }

    /** A zone ending within this distance of the path's end reaches the end, m. */
    private static final double kZoneEndSlack = 0.02;

    // Drawn on the sim/dashboard field (the "Pose" Field2d): the planned path and the point being tracked.
    private static final NetworkTable kPoseTable = NetworkTableInstance.getDefault().getTable("Pose");
    private static final StructArrayPublisher<Pose2d> kPathPub =
        kPoseTable.getStructArrayTopic("Path", Pose2d.struct).publish();
    private static final StructPublisher<Pose2d> kTargetPub =
        kPoseTable.getStructTopic("Target", Pose2d.struct).publish();

    private static final NetworkTable kFollowerTable = NetworkTableInstance.getDefault().getTable("PathFollower");
    private static final DoublePublisher kCrossTrackPub = kFollowerTable.getDoubleTopic("CrossTrackError").publish();
    private static final DoublePublisher kProgressPub = kFollowerTable.getDoubleTopic("Progress").publish();
    private static final BooleanPublisher kStalledPub = kFollowerTable.getBooleanTopic("Stalled").publish();

    private final HolonomicDrive m_drive;
    private final PathPlannerPath m_path;
    private final RobotConfig m_robotConfig;
    private final PositionPathFollower.Config m_config;
    private final boolean m_logging;
    private final List<Zone> m_zones;
    private final PathLogger m_logger = new PathLogger();

    // Heading override zones for this run, set by start()
    private List<OverrideZone> m_overrideZones = List.of();
    private OverrideZone m_activeZone;        // the zone overriding the heading this loop, or null
    private double m_zoneEntryTime;
    private Pose2d m_loopPose;                // this loop's pose and velocity, for the overrides
    private Translation2d m_loopVelocity;

    // Set by start()
    private PathPlannerPath m_activePath;
    private PathPlannerTrajectory m_trajectory;
    private PositionPathFollower m_follower;
    private Translation2d m_endPosition;
    private double m_goalEndVelocity;
    private double m_startTime;
    private boolean m_timeoutTooFarReported;

    /**
     * @param drive       the drivetrain
     * @param path        the path, as drawn for the blue alliance
     * @param robotConfig PathPlanner robot config, used to generate the speed profile
     * @param config      follower tuning
     * @param logging     true to write a CSV log file for this run (see {@link PathLogger})
     */
    public PathRun(
            HolonomicDrive drive,
            PathPlannerPath path,
            RobotConfig robotConfig,
            PositionPathFollower.Config config,
            boolean logging) {
        this(drive, path, robotConfig, config, logging, List.of());
    }

    /**
     * @param drive       the drivetrain
     * @param path        the path, as drawn for the blue alliance
     * @param robotConfig PathPlanner robot config, used to generate the speed profile
     * @param config      follower tuning
     * @param logging     true to write a CSV log file for this run (see {@link PathLogger})
     * @param zones       the path's event-marker zones; those registered with
     *                    {@link HeadingOverrides} override the heading
     */
    public PathRun(
            HolonomicDrive drive,
            PathPlannerPath path,
            RobotConfig robotConfig,
            PositionPathFollower.Config config,
            boolean logging,
            List<Zone> zones) {
        m_drive = drive;
        m_path = path;
        m_robotConfig = robotConfig;
        m_config = config;
        m_logging = logging;
        m_zones = List.copyOf(zones);
    }

    /** True when paths should be flipped to the red side of the field. */
    public static boolean shouldFlip() {
        return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    }

    /**
     * Starts the run: flips the path for the red alliance, generates the trajectory from the
     * robot's current state, and checks the robot is near the path's start.
     *
     * @return true to follow the path; false if the robot is too far from the start (the error has
     *         been reported): call {@link #holdStill()} every loop instead, and never finish
     */
    public boolean start() {
        m_activePath = shouldFlip() && !m_path.preventFlipping ? m_path.flipPath() : m_path;

        Pose2d pose = m_drive.getPose();
        ChassisVelocities fieldVelocity = m_drive.getRobotVelocity().toFieldRelative(pose.getRotation());
        m_trajectory = generateTrajectory(m_activePath, pose, fieldVelocity, m_robotConfig);

        // Refuse to run if the robot isn't near the path's start: following from far away would
        // cut straight across the field.
        Translation2d startPosition = m_trajectory.getStates().get(0).pose.getTranslation();
        double startOffset = pose.getTranslation().getDistance(startPosition);
        if (startOffset > m_config.startTolerance()) {
            DriverStationErrors.reportError(String.format(Locale.ROOT,
                "Path %s not run: robot is %.2f m from its start (startTolerance %.2f m). Holding still.",
                m_path.name, startOffset, m_config.startTolerance()), false);
            m_follower = null;
            return false;
        }

        m_goalEndVelocity = m_activePath.getGoalEndState().velocityMPS();
        PathConstraints limits = m_activePath.getGlobalConstraints();
        m_follower = new PositionPathFollower(m_trajectory, m_goalEndVelocity, m_config,
            limits.maxAngularVelocityRadPerSec(), limits.maxAngularAccelerationRadPerSecSq());
        m_follower.reset(new Translation2d(fieldVelocity.vx, fieldVelocity.vy));
        m_endPosition = m_trajectory.getStates().get(m_trajectory.getStates().size() - 1).pose.getTranslation();
        m_startTime = m_drive.currentTimeSeconds();
        m_timeoutTooFarReported = false;
        m_overrideZones = resolveOverrideZones();
        m_activeZone = null;

        // Uncomment to draw the whole trajectory on the field
        // kPathPub.set(m_trajectory.getStates().stream().map(s -> s.pose).toArray(Pose2d[]::new));
        return true;
    }

    /**
     * Opens the CSV log for this run, if logging is on. Call once after {@link #start()}.
     *
     * @param markerLines one line per event marker for the run info, e.g. "Bump at 5.75 m"
     */
    public void openLog(List<String> markerLines) {
        if (m_logging) {
            m_logger.open(m_path.name, runInfo(markerLines));
        }
    }

    /** Holds the robot still (for a run that {@link #start()} refused). */
    public void holdStill() {
        m_drive.driveRobotRelative(new ChassisVelocities());
    }

    /** One loop of path following: computes and sends the drive command, logs, publishes. */
    public void update() {
        Pose2d currentPose = m_drive.getPose();
        ChassisVelocities currentVelocity = m_drive.getRobotVelocity();
        ChassisVelocities actualFieldVelocity = currentVelocity.toFieldRelative(currentPose.getRotation());
        m_loopPose = currentPose;
        m_loopVelocity = new Translation2d(actualFieldVelocity.vx, actualFieldVelocity.vy);
        ChassisVelocities fieldCommand = m_follower.calculate(currentPose, m_loopVelocity, kLoopPeriod,
            m_overrideZones.isEmpty() ? null : this::overrideHeading);

        // Give up after pathTimeout, but only if close enough to the end to carry on from there.
        if (!m_follower.isFinished() && m_drive.currentTimeSeconds() - m_startTime >= m_config.pathTimeout()) {
            double toEnd = currentPose.getTranslation().getDistance(m_endPosition);
            if (toEnd <= m_config.pathTimeoutDistance()) {
                m_follower.endTimedOut();
            } else if (!m_timeoutTooFarReported) {
                DriverStationErrors.reportWarning(String.format(Locale.ROOT,
                    "Path %s reached pathTimeout but is %.2f m from its end (pathTimeoutDistance %.2f m); still trying",
                    m_path.name, toEnd, m_config.pathTimeoutDistance()), false);
                m_timeoutTooFarReported = true;
            }
        }
        ChassisVelocities robotCommand =
            fieldCommand.toRobotRelative(currentPose.getRotation()).discretize(kLoopPeriod);
        m_drive.driveRobotRelative(robotCommand);

        m_logger.log(m_follower, m_trajectory, currentPose, actualFieldVelocity, fieldCommand,
            m_activeZone != null && m_follower.isHeadingOverridden() ? m_activeZone.name : "");

        kTargetPub.set(m_follower.getTargetPose());
        kCrossTrackPub.set(m_follower.getCrossTrackError());
        kProgressPub.set(m_follower.getProgressFraction());
        kStalledPub.set(m_follower.isStalled());
    }

    /** True once the path is done (within tolerance, settled, or timed out). */
    public boolean isFinished() {
        return m_follower != null && m_follower.isFinished();
    }

    /**
     * Ends the run: closes the log, and if the path ended normally, warns if it didn't end within
     * tolerance and stops the robot if the path ends at rest.
     *
     * @param interrupted true if the command was cancelled (the robot isn't stopped)
     */
    public void end(boolean interrupted) {
        m_logger.close();
        kStalledPub.set(false);
        if (interrupted || m_follower == null || !m_follower.isFinished()) {
            return;
        }
        PositionPathFollower.FinishReason reason = m_follower.getFinishReason();
        if (reason != PositionPathFollower.FinishReason.TOLERANCE) {
            double missBy = m_drive.getPose().getTranslation().getDistance(m_endPosition);
            DriverStationErrors.reportWarning(String.format(Locale.ROOT,
                "Path %s ended by %s, %.2f m from its end point", m_path.name, reason, missBy), false);
        }
        if (Math.abs(m_goalEndVelocity) < 0.1) {
            m_drive.driveRobotRelative(new ChassisVelocities());
        }
    }

    /** The path as drawn (blue alliance). */
    public PathPlannerPath getPath() {
        return m_path;
    }

    /** The path being followed: flipped for the red alliance if needed. Valid after {@link #start()}. */
    public PathPlannerPath getActivePath() {
        return m_activePath;
    }

    /** The trajectory being followed. Valid after {@link #start()}. */
    public PathPlannerTrajectory getTrajectory() {
        return m_trajectory;
    }

    /** Distance along the path to the robot's progress point, m (0 before the run starts). */
    public double getProgressDistance() {
        return m_follower != null ? m_follower.getProgressDistance() : 0.0;
    }

    /**
     * The trajectory time at the robot's progress point, s: where along the planned schedule the
     * robot is by position, not by the clock (0 before the run starts).
     */
    public double getProgressTime() {
        return m_follower != null ? m_follower.getProgressTime() : 0.0;
    }

    /**
     * Distance along the path (m) at a waypoint-relative position, e.g. 1.5 = halfway between
     * waypoints 1 and 2. Used to place event markers.
     */
    public static double distanceAt(List<PathPoint> points, double waypointRelativePos) {
        double distance = 0.0;
        for (int i = 1; i < points.size(); i++) {
            PathPoint previous = points.get(i - 1);
            PathPoint point = points.get(i);
            double step = previous.position.getDistance(point.position);
            if (point.waypointRelativePos >= waypointRelativePos) {
                double span = point.waypointRelativePos - previous.waypointRelativePos;
                double fraction = span > 1e-9
                    ? Math.clamp((waypointRelativePos - previous.waypointRelativePos) / span, 0.0, 1.0)
                    : 1.0;
                return distance + fraction * step;
            }
            distance += step;
        }
        return distance;
    }

    /**
     * Places the zones whose names have a heading override along the path, and warns about
     * overlapping ones.
     */
    private List<OverrideZone> resolveOverrideZones() {
        List<OverrideZone> zones = new ArrayList<>();
        if (m_zones.isEmpty()) {
            return zones;
        }
        List<PathPoint> points = m_activePath.getAllPathPoints();
        double pathLength = distanceAt(points, Double.POSITIVE_INFINITY);
        for (Zone zone : m_zones) {
            HeadingOverride override = HeadingOverrides.resolve(zone.name(), m_path.name);
            if (override == null) {
                continue;
            }
            double start = distanceAt(points, zone.startPosition());
            double end = distanceAt(points, zone.endPosition());
            // A zone drawn to the last waypoint covers the end of the path, however the follower's
            // measure of the path's length differs from the waypoints'.
            if (end >= pathLength - kZoneEndSlack) {
                end = Double.POSITIVE_INFINITY;
            }
            zones.add(new OverrideZone(zone.name(), start, end, override));
        }
        for (int i = 0; i < zones.size(); i++) {
            for (int j = i + 1; j < zones.size(); j++) {
                OverrideZone a = zones.get(i);
                OverrideZone b = zones.get(j);
                if (a.start < b.end && b.start < a.end) {
                    DriverStationErrors.reportWarning(String.format(Locale.ROOT,
                        "Path %s: heading override zones \"%s\" and \"%s\" overlap; the one that starts later "
                            + "controls the heading where both apply", m_path.name, a.name, b.name), false);
                }
            }
        }
        return zones;
    }

    /**
     * The follower's {@link PositionPathFollower.HeadingSource}: the heading from the override zone
     * the robot is in (the one that started latest, if several), or null outside them.
     */
    private Rotation2d overrideHeading(double progressDistance, double remainingDistance, Rotation2d pathHeading) {
        OverrideZone zone = null;
        for (OverrideZone candidate : m_overrideZones) {
            if (!candidate.failed && candidate.contains(progressDistance)
                    && (zone == null || candidate.start >= zone.start)) {
                zone = candidate;
            }
        }
        double now = m_drive.currentTimeSeconds();
        if (zone != m_activeZone) {
            m_activeZone = zone;
            m_zoneEntryTime = now;
        }
        if (zone == null) {
            return null;
        }
        double zoneLength = zone.end - zone.start;
        double zoneFraction = Double.isFinite(zoneLength) && zoneLength > 1e-9
            ? Math.clamp((progressDistance - zone.start) / zoneLength, 0.0, 1.0)
            // A zone reaching the end of the path: measure against the remaining distance instead.
            : Math.clamp((progressDistance - zone.start)
                / Math.max(progressDistance - zone.start + remainingDistance, 1e-9), 0.0, 1.0);
        HeadingContext context = new HeadingContext(
            m_loopPose,
            m_loopVelocity,
            m_follower.getProgressFraction(),
            progressDistance,
            remainingDistance,
            pathHeading,
            zone.name,
            zoneFraction,
            now - m_zoneEntryTime,
            m_activePath != m_path);
        try {
            return zone.override.targetHeading(context);
        } catch (RuntimeException ex) {
            zone.failed = true;
            DriverStationErrors.reportError(String.format(Locale.ROOT,
                "Path %s: heading override \"%s\" threw %s; using the path's heading for the rest of this run",
                m_path.name, zone.name, ex), ex.getStackTrace());
            return null;
        }
    }

    /** Describes the run for its log's .txt file: what was run, where, and with which settings. */
    private String[] runInfo(List<String> markerLines) {
        PathConstraints limits = m_path.getGlobalConstraints();
        // The follower settings one per line, e.g. "  crossTrackKp=4.6"
        String settings = m_config.toString();
        String followerLines = "  " + settings.substring(settings.indexOf('[') + 1, settings.lastIndexOf(']'))
            .replace(", ", System.lineSeparator() + "  ");
        String eventLines = markerLines.isEmpty()
            ? "  none"
            : "  " + String.join(System.lineSeparator() + "  ", markerLines);
        List<String> zoneLines = new ArrayList<>();
        for (OverrideZone zone : m_overrideZones) {
            zoneLines.add(Double.isFinite(zone.end)
                ? String.format(Locale.ROOT, "%s from %.2f m to %.2f m", zone.name, zone.start, zone.end)
                : String.format(Locale.ROOT, "%s from %.2f m to the end", zone.name, zone.start));
        }
        String overrideLines = zoneLines.isEmpty()
            ? "  none"
            : "  " + String.join(System.lineSeparator() + "  ", zoneLines);
        return new String[] {
            String.format(Locale.ROOT, "path: %s  alliance: %s%s  %s  trajectory time: %.2f s",
                m_path.name,
                MatchState.getAlliance().map(Alliance::toString).orElse("none"),
                m_activePath != m_path ? " (flipped)" : "",
                RobotBase.isReal() ? "robot" : "simulation",
                m_trajectory.getTotalTimeSeconds()),
            String.format(Locale.ROOT,
                "path limits: max velocity %.2f m/s  max accel %.2f m/s2  max angular velocity %.0f deg/s  max angular accel %.0f deg/s2",
                limits.maxVelocityMPS(), limits.maxAccelerationMPSSq(),
                Math.toDegrees(limits.maxAngularVelocityRadPerSec()),
                Math.toDegrees(limits.maxAngularAccelerationRadPerSecSq())),
            String.format(Locale.ROOT,
                "robot config: mass %.1f kg  wheel COF %.2f  max drive speed %.2f m/s  drive current limit %.0f A",
                m_robotConfig.massKG, m_robotConfig.moduleConfig.wheelCOF,
                m_robotConfig.moduleConfig.maxDriveVelocityMPS, m_robotConfig.moduleConfig.driveCurrentLimit),
            "follower settings:",
            followerLines,
            "event markers:",
            eventLines,
            "heading override zones:",
            overrideLines,
        };
    }

    /**
     * Uses the path's precomputed "ideal" trajectory when the robot starts close to the path's
     * ideal starting speed and rotation (as PathPlanner does), otherwise generates one from the
     * robot's actual speed and rotation.
     */
    private static PathPlannerTrajectory generateTrajectory(
            PathPlannerPath path, Pose2d pose, ChassisVelocities fieldVelocity, RobotConfig robotConfig) {
        IdealStartingState ideal = path.getIdealStartingState();
        if (ideal != null) {
            double speed = Math.hypot(fieldVelocity.vx, fieldVelocity.vy);
            boolean idealVelocity = Math.abs(speed - ideal.velocityMPS()) <= 0.25;
            boolean idealRotation =
                Math.abs(pose.getRotation().minus(ideal.rotation()).getDegrees()) <= 30.0;
            if (idealVelocity && idealRotation) {
                Optional<PathPlannerTrajectory> trajectory = path.getIdealTrajectory(robotConfig);
                if (trajectory.isPresent()) {
                    return trajectory.get();
                }
            }
        }
        return path.generateTrajectory(fieldVelocity.toRobotRelative(pose.getRotation()), pose.getRotation(), robotConfig);
    }
}
