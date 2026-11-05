package frc.robot.opmodes;

import frc.robot.Robot;

import org.wpilib.opmode.Autonomous;

import org.team2102.pathplannerext.PathPlannerAutoOpMode;

/**
 * Simulation test: runs SimplePath and knocks the robot off it partway through
 * (deploy/pathplanner/autos/BumpTest.auto). The bump is the named command "Bump"
 * (see {@link org.team2102.pathplannerext.sim.BumpSimulator}); change its timing in the PathPlanner GUI.
 */
@Autonomous(name = "Bump Test")
public class BumpTestAuto extends PathPlannerAutoOpMode {
    public BumpTestAuto(Robot robot) {
        super("BumpTest");
    }
}
