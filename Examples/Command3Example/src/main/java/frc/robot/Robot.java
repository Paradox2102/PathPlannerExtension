// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;

// import org.wpilib.math.util.Units;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.command3.Scheduler;
import org.team2102.pathplannerext.AutoConfig;
import org.team2102.pathplannerext.sim.SimAlliance;

/**
 * The robot. With OpModeRobot there are no autonomousInit()/teleopInit()
 * methods; each mode the
 * driver can pick is its own class annotated with @Autonomous or @Teleop (see
 * the opmodes
 * package). OpModeRobot finds those classes automatically anywhere under the
 * frc.robot package.
 */
public class Robot extends OpModeRobot {
    private final RobotContainer m_robotContainer;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
            .withTimestampReplay()
            .withJoystickReplay();

    /*
     * Simulation only: start on the blue alliance; switch with "Sim/Blue Alliance"
     * in NetworkTables.
     */
    private final SimAlliance m_simAlliance = new SimAlliance(true);

    public Robot() {
        AutoConfig.setDefaults(AutoConfig.defaults().withLogging(true)); // Turn on path logging

        m_robotContainer = new RobotContainer();
    }

    /** Gives the opmodes access to the subsystems and commands. */
    public RobotContainer getRobotContainer() {
        return m_robotContainer;
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        Scheduler.getDefault().run();

        /*
         * This example of adding Limelight is very simple and may not be sufficient for
         * on-field use.
         * Users typically need to provide a standard deviation that scales with the
         * distance to target
         * and changes with number of tags available.
         *
         * This example is sufficient to show that vision integration is possible,
         * though exact implementation
         * of how to use vision should be tuned per-robot and to the team's
         * specification.
         */
        // if (kUseLimelight) {
        // var driveState = m_robotContainer.drivetrain.getState();
        // double headingDeg = driveState.Pose.getRotation().getDegrees();
        // double omegaRps = Units.radiansToRotations(driveState.Speeds.omega);

        // LimelightHelpers.SetRobotOrientation("limelight", headingDeg, 0, 0, 0, 0, 0);
        // var llMeasurement =
        // LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2("limelight");
        // if (llMeasurement != null && llMeasurement.tagCount > 0 && Math.abs(omegaRps)
        // < 2.0) {
        // m_robotContainer.drivetrain.addVisionMeasurement(llMeasurement.pose,
        // llMeasurement.timestampSeconds);
        // }
        // }
    }

    @Override
    public void disabledInit() {
    }

    @Override
    public void disabledPeriodic() {
    }

    @Override
    public void disabledExit() {
    }

    @Override
    public void simulationPeriodic() {
        m_simAlliance.update();
    }
}
