package frc.robot.opmodes;

import frc.robot.Robot;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.Autonomous;
import org.team2102.pathplannerext.HeadingOverrides;
import org.team2102.pathplannerext.PathPlannerAutoOpMode;

/**
 * Runs the PathPlanner auto "Test1": a straight path with two heading-override zones written with
 * arguments in the GUI, "Rotate(-45)" and then "Rotate(45)". One parameterized override,
 * registered as "Rotate", handles both: the robot faces -45 degrees in the first zone and
 * 45 degrees in the second, while driving straight.
 */
@Autonomous(name = "Rotate Zones")
public class RotateZonesAuto extends PathPlannerAutoOpMode {
    public RotateZonesAuto(Robot robot) {
        super(robot.getRobotContainer().getAutoLoader(), "Test1");
        HeadingOverrides.registerParameterized("Rotate",
            args -> context -> Rotation2d.fromDegrees(args.getDouble(0)));
    }
}
