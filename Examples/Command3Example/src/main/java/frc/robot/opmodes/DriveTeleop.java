package frc.robot.opmodes;

import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

import frc.robot.Robot;

/**
 * Teleop opmode. Driving is handled by the drivetrain's default command and the button
 * bindings in RobotContainer, which are active in every mode, so nothing extra is needed here.
 */
@Teleop(name = "Drive")
public class DriveTeleop implements OpMode {
    @SuppressWarnings("unused")
    private final Robot m_robot;

    public DriveTeleop(Robot robot) {
        m_robot = robot;
    }
}
