package org.team2102.pathplannerext.sim;

import org.wpilib.command3.Command;

/**
 * Simulation only: a command3 command that blocks the robot (holds it still) for a while, as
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
        return Command.noRequirements(coroutine -> {
            if (!block.start()) {
                return;
            }
            while (!block.update()) {
                coroutine.yield();
            }
            // finish() runs on exit, however the command ends (done or cancelled)
        }).whenExited(block::finish).named("Simulated Block " + seconds + "s");
    }
}
