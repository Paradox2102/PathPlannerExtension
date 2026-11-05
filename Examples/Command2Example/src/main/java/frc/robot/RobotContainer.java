// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.NamedCommands;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Function;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandGamepad;
import org.wpilib.command2.button.RobotModeTriggers;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.CtreSwerveDrive;

import org.team2102.pathplannerext.AutoConfig;
import org.team2102.pathplannerext.HolonomicDrive;
import org.team2102.pathplannerext.NamedCommandArgs;
import org.team2102.pathplannerext.PositionAutoBuilder;
import org.team2102.pathplannerext.sim.BlockSimulator;
import org.team2102.pathplannerext.sim.BumpSimulation;
import org.team2102.pathplannerext.sim.BumpSimulator;

public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();
    private final SwerveRequest.RobotCentric forwardStraight = new SwerveRequest.RobotCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandGamepad joystick = new CommandGamepad(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    /** The drivetrain as the path follower sees it. */
    private final HolonomicDrive pathDrive = new CtreSwerveDrive(drivetrain);

    /* Path following (per-auto settings: see AutoConfig) */
    /** Named commands that take arguments, e.g. "Block(2.5)" in the GUI is registered as "Block". */
    private final Map<String, Function<NamedCommandArgs, Command>> parameterizedCommands = new HashMap<>();

    public RobotContainer() {
        configureBindings();

        // Path-following defaults for every auto on this robot. Must be set before any auto
        // opmode is created. Start from the built-in values and change only what this robot needs:
        // AutoConfig.setDefaults(AutoConfig.builtIn()
        //     .withFollower(f -> f.withCrossTrackKp(4.6).withBrakingDecel(2.5)));

        // Register named commands here, the usual PathPlanner way, e.g.:
        // NamedCommands.registerCommand("Intake", intake.intakeCommand());

        // Simulation tests (they do nothing on a real robot):
        // "Bump" knocks the robot 0.5 m in field +y, odometry sees 30%.
        // "Bump(x, y)" or "Bump(x, y, seenFraction)" knocks it by (x, y) m instead.
        NamedCommands.registerCommand("Bump", BumpSimulator.command(pathDrive, BumpSimulation.Settings.defaults()));
        parameterizedCommands.put("Bump", args -> BumpSimulator.command(pathDrive,
            BumpSimulation.Settings.defaults()
                .withOffset(args.getDouble(0), args.getDouble(1))
                .withOdometrySeenFraction(args.getDouble(2, 0.3))));
        // "Block" holds the robot still for 3 s; "Block(seconds)" for that long.
        NamedCommands.registerCommand("Block", BlockSimulator.command(3.0));
        parameterizedCommands.put("Block", args -> BlockSimulator.command(args.getDouble(0)));

        // Named commands with arguments must be registered before AutoBuilder is configured and
        // before any auto is built.
        PositionAutoBuilder.registerParameterizedCommands(parameterizedCommands);
        // PathPlannerLib's AutoBuilder, following paths by position (PositionFollowPathCommand).
        PositionAutoBuilder.configure(drivetrain, pathDrive);
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final SwerveRequest.Idle idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        joystick.faceDown().whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.faceRight().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));

        joystick.dpadUp().whileTrue(drivetrain.applyRequest(() ->
            forwardStraight.withVelocityX(0.5).withVelocityY(0))
        );
        joystick.dpadDown().whileTrue(drivetrain.applyRequest(() ->
            forwardStraight.withVelocityX(-0.5).withVelocityY(0))
        );

        // Reset the field-centric heading on left bumper press.
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric).withName("Seed Field Centric"));

        drivetrain.registerTelemetry(logger::telemeterize);
    }
}
