package frc.robot.opmodes;

import frc.robot.Robot;

import org.wpilib.opmode.Autonomous;

import org.team2102.pathplannerext.PathPlannerAutoOpMode;

/**
 * Simulation test: runs SimplePath and blocks the robot partway through
 * (deploy/pathplanner/autos/BlockTest.auto). The block is the named command "Block"
 * (see {@link org.team2102.pathplannerext.sim.BlockSimulator}); change its timing in the PathPlanner GUI.
 */
@Autonomous(name = "Block Test")
public class BlockTestAuto extends PathPlannerAutoOpMode {
    public BlockTestAuto(Robot robot) {
        super("BlockTest");
    }
}
