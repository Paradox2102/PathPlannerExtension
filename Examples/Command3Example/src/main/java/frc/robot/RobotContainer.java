// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Function;
import java.util.function.Supplier;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.RobotModeTriggers;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.CtreSwerveDrive;

import org.team2102.pathplannerext.HolonomicDrive;
import org.team2102.pathplannerext.NamedCommandArgs;
import org.team2102.pathplannerext.PathEventTrigger;
import org.team2102.pathplannerext.PathPlannerAutoLoader;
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
    /** Commands that PathPlanner autos can run by name ("named" blocks in the GUI). */
    private final Map<String, Supplier<Command>> namedCommands = new HashMap<>();
    /** Named commands that take arguments, e.g. "Block(2.5)" in the GUI is registered as "Block". */
    private final Map<String, Function<NamedCommandArgs, Command>> parameterizedCommands = new HashMap<>();
    private final PathPlannerAutoLoader autoLoader;

    public RobotContainer() {
        configureBindings();

        // Path-following defaults for every auto on this robot. Must be set before any auto
        // opmode is created. Start from the built-in values and change only what this robot needs:
        // AutoConfig.setDefaults(AutoConfig.builtIn()
        //     .withFollower(f -> f.withCrossTrackKp(4.6).withBrakingDecel(2.5)));

        // Register named commands here, e.g.:
        // namedCommands.put("Intake", () -> intake.intakeCommand());

        // Simulation tests (they do nothing on a real robot):
        // "Bump" knocks the robot 0.5 m in field +y, odometry sees 30%.
        // "Bump(x, y)" or "Bump(x, y, seenFraction)" knocks it by (x, y) m instead.
        namedCommands.put("Bump", () -> BumpSimulator.command(pathDrive, BumpSimulation.Settings.defaults()));
        parameterizedCommands.put("Bump", args -> BumpSimulator.command(pathDrive,
            BumpSimulation.Settings.defaults()
                .withOffset(args.getDouble(0), args.getDouble(1))
                .withOdometrySeenFraction(args.getDouble(2, 0.3))));
        // "Block" holds the robot still for 3 s; "Block(seconds)" for that long.
        namedCommands.put("Block", () -> BlockSimulator.command(3.0));
        parameterizedCommands.put("Block", args -> BlockSimulator.command(args.getDouble(0)));

        // Event triggers: react to markers by name (markers that only have a name work too).
        // Test: a point marker named "Kick" bumps the robot; a zone named "TestZone" shows
        // "Sim/In TestZone" true in NetworkTables while the robot is inside it.
        // A point marker named "GotHere" prints a message when the robot passes it.
        new PathEventTrigger("GotHere").onTrue(Command.noRequirements(coroutine ->
            System.out.println("Passed the GotHere marker")).named("GotHere"));

        new PathEventTrigger("Kick").onTrue(BumpSimulator.command(pathDrive, BumpSimulation.Settings.defaults().withOffset(1, 1)));
        BooleanPublisher inTestZone = NetworkTableInstance.getDefault().getBooleanTopic("Sim/In TestZone").publish();
        inTestZone.set(false);
        new PathEventTrigger("TestZone").whileTrue(Command.noRequirements(coroutine -> {
            inTestZone.set(true);
            coroutine.park();
        }).whenCanceled(() -> inTestZone.set(false)).named("In TestZone"));

        autoLoader = PathPlannerAutoLoader.fromGuiSettings(
            drivetrain, pathDrive, namedCommands, parameterizedCommands);
    }

    /*
     * These bindings are made when RobotContainer is constructed, outside of any opmode or command,
     * so command3 treats them as global: they stay active in every opmode.
     */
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
        // (CommandSwerveDrivetrain.controllableDuringDisabled() lets this command run while
        // disabled; command3 has no ignoringDisable().)
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle)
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

        // CTRE's SysId bindings (back/start + X/Y) were not ported to command3. WPILib 2027
        // alpha-8 adds command3 SysIdRoutine, so they could be added back if needed.

        // Reset the field-centric heading on left bumper press.
        joystick.leftBumper().onTrue(
            drivetrain.run(coroutine -> drivetrain.seedFieldCentric()).named("Seed Field Centric")
        );

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    /** Builds commands from PathPlanner autos; used by the auto opmodes. */
    public PathPlannerAutoLoader getAutoLoader() {
        return autoLoader;
    }
}
