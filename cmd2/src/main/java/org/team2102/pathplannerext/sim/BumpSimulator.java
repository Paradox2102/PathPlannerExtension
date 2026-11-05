package org.team2102.pathplannerext.sim;

import org.wpilib.command2.Command;
import org.wpilib.command2.FunctionalCommand;
import org.wpilib.math.geometry.Pose2d;

import org.team2102.pathplannerext.HolonomicDrive;

/**
 * Simulation only: a command2 command that bumps the robot off its path and lets the pose
 * estimate catch up, as described in {@link BumpSimulation}. It requires nothing, so it doesn't
 * interrupt path following. Does nothing on a real robot.
 */
public final class BumpSimulator {
    private BumpSimulator() {}

    /** The simulated true pose while a bump is being corrected, otherwise {@code estimatedPose}. */
    public static Pose2d truePoseOr(Pose2d estimatedPose) {
        return BumpSimulation.truePoseOr(estimatedPose);
    }

    /**
     * Creates the bump command.
     *
     * @param drivetrain the drivetrain whose pose estimate is bumped and corrected
     * @param settings   the bump, e.g. {@code BumpSimulation.Settings.defaults()}
     */
    public static Command command(HolonomicDrive drivetrain, BumpSimulation.Settings settings) {
        BumpSimulation bump = new BumpSimulation(drivetrain, settings);
        boolean[] running = new boolean[1];
        return new FunctionalCommand(
            () -> running[0] = bump.start(),
            () -> {
                if (running[0] && bump.update()) {
                    running[0] = false;
                }
            },
            interrupted -> bump.finish(),
            () -> !running[0]
        ).withName("Simulated Bump");
    }
}
