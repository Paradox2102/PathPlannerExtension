package org.team2102.pathplannerext.sim;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.RobotBase;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.NetworkTableInstance;

/**
 * Simulation only: simulates the robot being blocked (e.g. pinned by another robot) for a while.
 * <p>
 * While blocked, the drivetrain should ignore every drive command and hold still, so whatever
 * command is running keeps running and commanding as if nothing were wrong. This needs a hook in
 * the drivetrain: wherever it applies drive commands, substitute "hold still" while
 * {@link #isBlocked()} is true. For example, in CTRE's generated CommandSwerveDrivetrain:
 * <pre>{@code
 * @Override
 * public void setControl(SwerveRequest request) {
 *     super.setControl(BlockSimulation.isBlocked() ? m_holdStill : request);
 * }
 * }</pre>
 * Without the hook, a block has no effect. Odometry correctly shows the robot not moving; a real
 * blocked robot's wheels may also slip, which this doesn't model.
 * <p>
 * Shown as "PathFollower/Blocked" and logged in the path CSV ({@code blocked}). Does nothing on a
 * real robot. This class has no command framework: {@code BlockSimulator} (command2 or command3)
 * wraps it in a command that requires nothing, so it can run alongside path following, e.g. as the
 * named command "Block" in a PathPlanner auto.
 */
public final class BlockSimulation {
    private static final BooleanPublisher kBlockedPub = NetworkTableInstance.getDefault()
        .getTable("PathFollower").getBooleanTopic("Blocked").publish();

    private static volatile boolean s_blocked;

    private final double m_seconds;
    private double m_start;

    /** True while a simulated block is holding the robot still. Always false on a real robot. */
    public static boolean isBlocked() {
        return s_blocked;
    }

    /**
     * @param seconds how long the robot is blocked
     */
    public BlockSimulation(double seconds) {
        m_seconds = seconds;
    }

    /**
     * Starts the block. Call once when the command starts.
     *
     * @return false if it didn't run (on a real robot), in which case don't call {@link #update()}
     */
    public boolean start() {
        if (RobotBase.isReal()) {
            DriverStationErrors.reportWarning("BlockSimulator only runs in simulation; ignored", false);
            return false;
        }
        m_start = now();
        setBlocked(true);
        return true;
    }

    /**
     * Call once per loop after {@link #start()}.
     *
     * @return true when the block time is up: call {@link #finish()}
     */
    public boolean update() {
        return now() - m_start >= m_seconds;
    }

    /** Ends the block. Call when done or cancelled. */
    public void finish() {
        setBlocked(false);
    }

    /** Wall-clock time, s (the sim's robot time can pause; a block should last real seconds). */
    private static double now() {
        return System.nanoTime() * 1.0e-9;
    }

    private static void setBlocked(boolean blocked) {
        s_blocked = blocked;
        kBlockedPub.set(blocked);
    }
}
