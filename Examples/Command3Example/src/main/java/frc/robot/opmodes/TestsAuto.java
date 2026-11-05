package frc.robot.opmodes;

import org.wpilib.opmode.Autonomous;

import org.team2102.pathplannerext.AutoConfig;
import org.team2102.pathplannerext.PathPlannerAutoOpMode;

import frc.robot.Robot;

/** Runs the PathPlanner auto "Tests" (deploy/pathplanner/autos/Tests.auto). */
@Autonomous(name = "Tests")
public class TestsAuto extends PathPlannerAutoOpMode {
    public TestsAuto(Robot robot) {
        // The tuned values are now the defaults, so no overrides are needed. To experiment:
        // super(robot.getRobotContainer().getAutoLoader(), "Tests", AutoConfig.defaults().
        //     withFollower(f -> f.withDirectionLookahead(0.12)));
        super(robot.getRobotContainer().getAutoLoader(), "Tests", AutoConfig.defaults());
    }
}
