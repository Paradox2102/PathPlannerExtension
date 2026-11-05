package org.team2102.pathplannerext.sim;

import org.wpilib.command2.Command;
import org.wpilib.command2.FunctionalCommand;

/**
 * Simulation only: a command2 command that blocks the robot (holds it still) for a while, as
 * described in {@link BlockSimulation}, which also explains the drivetrain hook it needs. It
 * requires nothing, so it can run alongside path following. Does nothing on a real robot.
 */
public final class BlockSimulator {
    private BlockSimulator() {}

    /** True while a simulated block is holding the robot still. Always false on a real robot. */
    public static boolean isBlocked() {
        return BlockSimulation.isBlocked();
    }

    /**
     * Creates a command that blocks the robot for a while.
     *
     * @param seconds how long the robot is blocked
     */
    public static Command command(double seconds) {
        BlockSimulation block = new BlockSimulation(seconds);
        boolean[] running = new boolean[1];
        return new FunctionalCommand(
            () -> running[0] = block.start(),
            () -> {
                if (running[0] && block.update()) {
                    running[0] = false;
                }
            },
            interrupted -> block.finish(),
            () -> !running[0]
        ).withName("Simulated Block " + seconds + "s");
    }
}
