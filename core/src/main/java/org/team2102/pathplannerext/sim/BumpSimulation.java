package org.team2102.pathplannerext.sim;

import java.util.ArrayDeque;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;

import org.team2102.pathplannerext.HolonomicDrive;

/**
 * Simulation only: simulates the robot being knocked off its path, and the pose estimate catching
 * up with where it really is.
 * <p>
 * In a real hit, odometry sees only part of the shove (the wheels skid) and AprilTag vision
 * corrects the rest over time. This models that:
 * <ol>
 *   <li>At the bump, the pose estimate jumps by the part of the offset odometry sees
 *       ({@code odometrySeenFraction}), plus all of the rotation (the gyro sees that).</li>
 *   <li>It then tracks where the robot "really" is: the full offset, moved along with the robot's
 *       measured motion.</li>
 *   <li>A fake camera reports that true position to the drivetrain's pose estimator, at
 *       {@code cameraRate} with {@code cameraLatency} delay and {@code visionStdDev} trust, so the
 *       estimate converges the same way it would on the robot.</li>
 * </ol>
 * The true position is drawn on the field as "Pose/True" while the bump is being corrected (and
 * removed when it ends), and logged in the path CSV ({@code true_x}, {@code true_y}). Does nothing
 * on a real robot.
 * <p>
 * This class has no command framework: {@code BumpSimulator} (command2 or command3) wraps it in a
 * command that requires nothing, so it can run alongside path following, e.g. as the named
 * command "Bump" in a PathPlanner auto.
 * <p>
 * With {@code odometrySeenFraction} = 1 there is nothing for vision to correct: the estimate just
 * jumps by the full offset, which tests an instant, perfectly measured bump.
 */
public final class BumpSimulation {
    /**
     * Bump settings.
     *
     * @param offsetX              how far the robot is knocked, field x, m
     * @param offsetY              how far the robot is knocked, field y, m
     * @param rotationDegrees      how far the robot is spun, degrees (seen fully by the gyro)
     * @param odometrySeenFraction fraction of the offset odometry sees, 0 to 1
     * @param cameraRate           fake camera measurements per second (at most the 50 Hz loop rate)
     * @param cameraLatency        how old each camera measurement is when it arrives, s
     * @param visionStdDev         x/y standard deviation given with each measurement, m. Use the
     *                             same value as the robot's vision code; larger = trusted less =
     *                             slower correction.
     * @param duration             how long the fake camera runs after the bump, s
     */
    public record Settings(
            double offsetX,
            double offsetY,
            double rotationDegrees,
            double odometrySeenFraction,
            double cameraRate,
            double cameraLatency,
            double visionStdDev,
            double duration) {

        /** Knocked 0.5 m in field +y, odometry sees 30%, 30 Hz camera, 40 ms latency, CTRE's default 0.9 m trust. */
        public static Settings defaults() {
            return new Settings(0.0, 0.5, 0.0, 0.3, 30.0, 0.040, 0.9, 3.0);
        }

        /** Returns a copy with a different offset, field-relative, m. */
        public Settings withOffset(double x, double y) {
            return new Settings(x, y, rotationDegrees, odometrySeenFraction, cameraRate, cameraLatency, visionStdDev, duration);
        }

        /** Returns a copy with a different spin, degrees. */
        public Settings withRotationDegrees(double value) {
            return new Settings(offsetX, offsetY, value, odometrySeenFraction, cameraRate, cameraLatency, visionStdDev, duration);
        }

        /** Returns a copy with a different fraction of the offset seen by odometry, 0 to 1. */
        public Settings withOdometrySeenFraction(double value) {
            return new Settings(offsetX, offsetY, rotationDegrees, value, cameraRate, cameraLatency, visionStdDev, duration);
        }

        /** Returns a copy with a different camera rate, measurements per second. */
        public Settings withCameraRate(double value) {
            return new Settings(offsetX, offsetY, rotationDegrees, odometrySeenFraction, value, cameraLatency, visionStdDev, duration);
        }

        /** Returns a copy with a different camera latency, s. */
        public Settings withCameraLatency(double value) {
            return new Settings(offsetX, offsetY, rotationDegrees, odometrySeenFraction, cameraRate, value, visionStdDev, duration);
        }

        /** Returns a copy with a different vision x/y standard deviation, m. */
        public Settings withVisionStdDev(double value) {
            return new Settings(offsetX, offsetY, rotationDegrees, odometrySeenFraction, cameraRate, cameraLatency, value, duration);
        }

        /** Returns a copy with a different fake camera run time, s. */
        public Settings withDuration(double value) {
            return new Settings(offsetX, offsetY, rotationDegrees, odometrySeenFraction, cameraRate, cameraLatency, visionStdDev, value);
        }
    }

    /*
     * Published as a list of poses so it can be emptied: the field view shows the "True" marker
     * only while a bump is being corrected (one pose), and removes it afterwards (no poses).
     */
    private static final StructArrayPublisher<Pose2d> kTruePub = NetworkTableInstance.getDefault()
        .getTable("Pose").getStructArrayTopic("True", Pose2d.struct).publish();
    private static final Pose2d[] kNoPoses = new Pose2d[0];

    /** The simulated true pose while a bump is being corrected, else null. */
    private static volatile Pose2d s_truePose;

    /** The simulated true pose while a bump is being corrected, otherwise {@code estimatedPose}. */
    public static Pose2d truePoseOr(Pose2d estimatedPose) {
        Pose2d truePose = s_truePose;
        return truePose != null ? truePose : estimatedPose;
    }

    private final HolonomicDrive m_drive;
    private final Settings m_settings;

    // State of the current bump.
    /** Recent true positions, {time, x, y}, so the camera can report them with latency. */
    private final ArrayDeque<double[]> m_history = new ArrayDeque<>();
    private Matrix<N3, N1> m_stdDevs;
    private Translation2d m_truth;
    private double m_cameraPeriod;
    private double m_start;
    private double m_last;
    private double m_nextCamera;

    /**
     * @param drive    the drivetrain whose pose estimate is bumped and corrected
     * @param settings the bump
     */
    public BumpSimulation(HolonomicDrive drive, Settings settings) {
        m_drive = drive;
        m_settings = settings;
    }

    /**
     * Applies the bump. Call once when the command starts.
     *
     * @return false if it didn't run (on a real robot), in which case don't call {@link #update()}
     */
    public boolean start() {
        if (RobotBase.isReal()) {
            DriverStationErrors.reportWarning("BumpSimulator only runs in simulation; ignored", false);
            return false;
        }

        // The bump: the estimate jumps by what odometry sees; the truth moves by the full offset.
        Pose2d before = m_drive.getPose();
        Translation2d offset = new Translation2d(m_settings.offsetX(), m_settings.offsetY());
        Rotation2d spin = new Rotation2d(Math.toRadians(m_settings.rotationDegrees()));
        Rotation2d newRotation = before.getRotation().plus(spin);
        m_drive.resetPose(new Pose2d(
            before.getTranslation().plus(offset.times(m_settings.odometrySeenFraction())), newRotation));
        m_truth = before.getTranslation().plus(offset);
        s_truePose = new Pose2d(m_truth, newRotation);

        // Vision trusts x/y as given; rotation is ignored (the gyro already has it right).
        m_stdDevs = new Matrix<>(N3.instance, N1.instance);
        m_stdDevs.set(0, 0, m_settings.visionStdDev());
        m_stdDevs.set(1, 0, m_settings.visionStdDev());
        m_stdDevs.set(2, 0, 1.0e6);

        m_history.clear();
        m_cameraPeriod = 1.0 / m_settings.cameraRate();
        m_start = m_drive.currentTimeSeconds();
        m_last = m_start;
        m_nextCamera = m_start + m_cameraPeriod;
        m_history.addLast(new double[] {m_start, m_truth.getX(), m_truth.getY()});
        return true;
    }

    /**
     * Moves the true position along with the robot and runs the fake camera. Call once per loop
     * after {@link #start()}.
     *
     * @return true when the fake camera has run for {@code duration}: call {@link #finish()}
     */
    public boolean update() {
        // Move the truth along with the robot's measured motion.
        double now = m_drive.currentTimeSeconds();
        double dt = now - m_last;
        m_last = now;
        Pose2d estimatedPose = m_drive.getPose();
        ChassisVelocities fieldVelocity = m_drive.getRobotVelocity().toFieldRelative(estimatedPose.getRotation());
        m_truth = m_truth.plus(new Translation2d(fieldVelocity.vx * dt, fieldVelocity.vy * dt));
        Pose2d truePose = new Pose2d(m_truth, estimatedPose.getRotation());
        s_truePose = truePose;
        kTruePub.set(new Pose2d[] {truePose});
        m_history.addLast(new double[] {now, m_truth.getX(), m_truth.getY()});

        // Fake camera: report where the robot really was cameraLatency ago.
        if (now >= m_nextCamera) {
            m_nextCamera = Math.max(m_nextCamera + m_cameraPeriod, now);
            double sampleTime = now - m_settings.cameraLatency();
            double[] sample = sampleAt(m_history, sampleTime);
            if (sample != null) {
                m_drive.addVisionMeasurement(
                    new Pose2d(sample[1], sample[2], estimatedPose.getRotation()), sampleTime, m_stdDevs);
            }
        }
        return now - m_start >= m_settings.duration();
    }

    /** Ends the bump (stops reporting a true pose, and removes it from the field). Call when done or cancelled. */
    public void finish() {
        s_truePose = null;
        kTruePub.set(kNoPoses);
    }

    /**
     * Returns the newest recorded true position at or before {@code sampleTime}, or null if there
     * is none yet, and drops older entries that are no longer needed.
     */
    private static double[] sampleAt(ArrayDeque<double[]> history, double sampleTime) {
        double[] sample = null;
        while (!history.isEmpty() && history.peekFirst()[0] <= sampleTime) {
            sample = history.pollFirst();
        }
        if (sample != null) {
            history.addFirst(sample); // keep it: it may be the newest sample for the next camera frame too
        }
        return sample;
    }
}
