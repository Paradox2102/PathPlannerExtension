package frc.robot.opmodes;

import frc.robot.Robot;

import org.wpilib.opmode.Autonomous;
import org.team2102.pathplannerext.PathPlannerAutoOpMode;

/**
 * Runs the PathPlanner auto "LeftSweepBump": a "Kick" point marker on the path knocks the
 * simulated robot off the path (see the PathEventTrigger in RobotContainer), and the robot recovers.
 */
@Autonomous(name = "Left Sweep Bump")
public class LeftSweepBumpAuto extends PathPlannerAutoOpMode {
    public LeftSweepBumpAuto(Robot robot) {
        super(robot.getRobotContainer().getAutoLoader(), "LeftSweepBump"); //,AutoConfig.builtIn().withFollower(f -> f.withPathTimeout(3.0)));
    }
}
