package frc.robot.opmodes;

import frc.robot.Robot;

import org.wpilib.opmode.Autonomous;
import org.team2102.pathplannerext.AutoConfig;
import org.team2102.pathplannerext.PathPlannerAutoOpMode;

/**
 * Runs the PathPlanner auto "LeftSweep"
 * (deploy/pathplanner/autos/LeftSweep.auto).
 */
@Autonomous(name = "Left Sweep")
public class LeftSweepAuto extends PathPlannerAutoOpMode {
    public LeftSweepAuto(Robot robot) {
        super("LeftSweep"); //,AutoConfig.builtIn().withFollower(f -> f.withPathTimeout(3.0)));
    }
}
