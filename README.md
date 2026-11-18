# pathplannerext

Position-based PathPlanner path following for WPILib (team 2102): the robot follows a path by
where it is along it, not by the clock.

- `core/` - no command framework: the follower (`PositionPathFollower`), one path run
  (`PathRun`), logging, settings (`AutoConfig`), named-command arguments, heading overrides, the
  drivetrain interface (`HolonomicDrive`), and the simulation tests (`BumpSimulation`,
  `BlockSimulation`).
- `cmd3/` - command3 (v3): `PathFollowCommands`, our own auto loader (`PathPlannerAutoLoader`,
  since PathPlannerLib has no command3 support), `PathEventTrigger` (the command3 version of
  PathPlannerLib's `EventTrigger`), the opmode base, sim test commands.
- `cmd2/` - command2 (v2): `PositionFollowPathCommand` and `PositionAutoBuilder`, which plug into
  PathPlannerLib's own `AutoBuilder`, so autos, `NamedCommands`, event markers and
  `EventTrigger`s work the usual PathPlanner way. Also the opmode base and sim test commands.

## What's in this repository

```
build.gradle, settings.gradle, gradlew   build the library jars (see "Or use the jars")
core/      the library: framework-free part (always needed)
cmd3/      the library: command3 part
cmd2/      the library: command2 part
Examples/
  Command3Example/   a complete command3 robot project (CTRE swerve, runs in simulation)
  Command2Example/   the same for command2
docs/      development notes
```

The examples are the quickest way to see it working: open one, run it in simulation, and pick an
auto. [Examples/README.md](Examples/README.md) explains what they contain and which parts you
replace for your own robot.

## Requirements

- WPILib 2027 (built and tested with 2027.0.0-alpha-8)
- PathPlannerLib 2027.0.0-alpha-4.1 vendordep
- the command3 or command2 vendordep, matching the part of the library you use

## Using it in your robot project

A robot project uses `core` plus one of `cmd2` / `cmd3` (never both: WPILib doesn't allow both
command vendordeps in one project). There is no jar yet: the robot project compiles the library's
source along with its own. Put this repository (or a copy of its `core`, `cmd2` and `cmd3`
folders) next to your robot project, and add the source folders to the project's
`build.gradle`:

```groovy
def PATHPLANNEREXT = '../PathPlannerExtension'   // where you put the library, relative to this project
sourceSets.main.java.srcDirs += [
    "${PATHPLANNEREXT}/core/src/main/java",
    "${PATHPLANNEREXT}/cmd3/src/main/java",   // or cmd2 for a command2 project
]
```

The examples do exactly this, with `PATHPLANNEREXT = '../..'` because they live inside the
repository.

### Or use the jars

The library can also be built as three jars, one per part, each with its source inside (so
IDEs show the source without extra setup). From the repository's root folder:

```
gradlew jar
```

This needs a Java 25 JDK (the one installed with WPILib works) and the WPILib 2027 install on
the computer: WPILib's jars come from its local maven folder, PathPlannerLib's from its online
repository (cached after the first build). The jars are written to:

```
core/build/libs/pathplannerext-core-<version>.jar
cmd2/build/libs/pathplannerext-cmd2-<version>.jar
cmd3/build/libs/pathplannerext-cmd3-<version>.jar
```

Copy `core` plus `cmd2` or `cmd3` into a `libs` folder in the robot project, and add them to its
`build.gradle` instead of the source folders:

```groovy
dependencies {
    implementation fileTree(dir: 'libs', include: ['pathplannerext-core-*.jar', 'pathplannerext-cmd3-*.jar'])
}
```

The jars contain only this library: WPILib, PathPlannerLib and the command framework come from
the robot project's own WPILib install and vendordeps. The versions the library is built
against are set at the top of the root `build.gradle`.

## Connecting your drivetrain

The follower talks to the drivetrain through `HolonomicDrive` (pose, measured velocity, drive
robot-relative, reset pose, time). Implement it for your drivetrain. For CTRE's generated
(Tuner X) swerve, copy `CtreSwerveDrive` from the examples
(`Examples/Command3Example/src/main/java/frc/robot/subsystems/CtreSwerveDrive.java`); it is a few
lines wrapping the drivetrain. The library itself doesn't depend on CTRE.

## command3 setup

```java
HolonomicDrive pathDrive = new CtreSwerveDrive(drivetrain);   // or your own HolonomicDrive
PathPlannerAutoLoader autoLoader = PathPlannerAutoLoader.fromGuiSettings(
    drivetrain, pathDrive, namedCommands, parameterizedCommands);
```

## command2 setup

```java
HolonomicDrive pathDrive = new CtreSwerveDrive(drivetrain);   // or your own HolonomicDrive
NamedCommands.registerCommand("Intake", intake.intakeCommand());
PositionAutoBuilder.registerParameterizedCommands(parameterizedCommands);  // "Shoot(4.5)" etc.
PositionAutoBuilder.configure(drivetrain, pathDrive);
// then new PathPlannerAuto("Name"), AutoBuilder.buildAutoChooser(), or
// PositionAutoBuilder.buildAuto("Name", AutoConfig...) for per-auto settings
```

## Heading overrides

An event-marker **zone** can take over the robot's heading while the robot is inside it, for
example to aim while driving. Register an override by zone name at startup (like
`NamedCommands`); every zone with that name, on any path, then uses it:

```java
// Aim while inside any zone named "AimHub". The context has the robot's pose, measured
// field-relative velocity, progress along the path and zone, and the path's own heading.
HeadingOverrides.register("AimHub", context -> shooter.aimHeading(context.pose(), context.fieldVelocity()));

// Zones written with arguments in the GUI, e.g. "Face(90)"
HeadingOverrides.registerParameterized("Face",
    args -> context -> Rotation2d.fromDegrees(args.getDouble(0)));
```

- Only the heading changes; the robot still drives along the path. Return `null` to use the
  path's heading for that loop.
- Entering and leaving a zone are smoothed within the path's max angular velocity and
  acceleration, and a heading that keeps changing (a moving target) gets a matching turn-rate
  feedforward.
- A zone that reaches the end of the path sets the final heading: the path only finishes once the
  robot is within `rotationTolerance` of the override's heading. A zone from the first waypoint to
  the last overrides the whole path.
- If override zones overlap, the one that starts later wins. Unregistered zone names are ordinary
  event zones. A zone's command and `EventTrigger` still run as usual.
- The log's `heading_override` column names the active zone, `target_rot_deg` is the heading
  actually tracked and `path_rot_deg` the path's own.

Works the same with command2 and command3.

## Event markers

Marker commands run while the path is driving, so they must not require the drivetrain. Such a
marker command is reported as an error when the auto is built: in command3 its command is
skipped; in command2 it is reported (PathPlannerLib would run it alongside the follower, and the
two would fight over the drivetrain). Put drivetrain commands between paths in the auto instead.

## Acknowledgments

- [PathPlanner / PathPlannerLib](https://github.com/mjansen4857/pathplanner) by Michael Jansen:
  this library follows PathPlanner paths and uses PathPlannerLib for loading paths, generating
  trajectories, flipping for the red alliance and (in command2) autos and event markers.
- [WPILib](https://github.com/wpilibsuite/allwpilib): the robot framework, geometry and command
  frameworks this is built on.
- Joe Lockwood's fork of PathPlannerLib, for the idea of also requiring the robot's measured
  speed to be low before a path counts as finished.

## License

MIT; see [LICENSE](LICENSE).
