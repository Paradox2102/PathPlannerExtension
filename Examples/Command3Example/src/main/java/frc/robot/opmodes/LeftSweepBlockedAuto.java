package frc.robot.opmodes;

import frc.robot.Robot;

import org.wpilib.opmode.Autonomous;
import org.team2102.pathplannerext.PathPlannerAutoOpMode;

/**
 * Runs the PathPlanner auto "LeftSweepBlocked"
 *
 */
@Autonomous(name = "Left Sweep Blocked")
public class LeftSweepBlockedAuto extends PathPlannerAutoOpMode {
    public LeftSweepBlockedAuto(Robot robot) {
        super(robot.getRobotContainer().getAutoLoader(), "LeftSweepBlocked"); //,AutoConfig.builtIn().withFollower(f -> f.withPathTimeout(3.0)));
    }
}
