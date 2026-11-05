package org.team2102.pathplannerext;

import java.io.File;
import java.nio.file.Files;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Set;
import java.util.function.Function;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.RobotConfig;

import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Filesystem;

/**
 * Sets up PathPlannerLib's {@link AutoBuilder} (command2) to follow paths by position with
 * {@link PositionFollowPathCommand}. Everything else is standard PathPlannerLib: autos are built
 * with {@link PathPlannerAuto} or {@link AutoBuilder#buildAutoChooser()}, named commands are
 * registered with {@link NamedCommands}, and event markers and {@code EventTrigger}s work as
 * usual.
 * <p>
 * Typical use, in RobotContainer:
 * <pre>{@code
 * NamedCommands.registerCommand("Intake", intake.intakeCommand());
 * PositionAutoBuilder.registerParameterizedCommands(Map.of(
 *     "Shoot", args -> shooter.shootCommand(args.getDouble(0))));   // "Shoot(4.5)" in the GUI
 * PositionAutoBuilder.configure(drivetrain, pathDrive);   // pathDrive: your HolonomicDrive
 * }</pre>
 * Settings for all autos come from {@link AutoConfig#defaults()}; to use different settings for
 * one auto, build it with {@link #buildAuto(String, AutoConfig)}.
 */
public final class PositionAutoBuilder {
    /** The settings for the auto being built, or null for the defaults. */
    private static AutoConfig s_buildingConfig;

    private PositionAutoBuilder() {}

    /**
     * Configures AutoBuilder, using the robot config from the PathPlanner GUI settings
     * (deploy/pathplanner/settings.json). If that can't be loaded, the error is reported and every
     * path does nothing. Call once, after registering named commands.
     *
     * @param drivetrain the drivetrain subsystem (path commands require it)
     * @param drive      the drivetrain, as the path follower sees it
     */
    public static void configure(Subsystem drivetrain, HolonomicDrive drive) {
        RobotConfig robotConfig = null;
        try {
            robotConfig = RobotConfig.fromGUISettings();
        } catch (Exception ex) {
            DriverStationErrors.reportError(
                "Failed to load PathPlanner robot config (settings.json): " + ex, ex.getStackTrace());
        }
        configure(drivetrain, drive, robotConfig);
    }

    /**
     * Configures AutoBuilder. Call once, after registering named commands.
     *
     * @param drivetrain  the drivetrain subsystem (path commands require it)
     * @param drive       the drivetrain, as the path follower sees it
     * @param robotConfig PathPlanner robot config; if null, every path does nothing
     */
    public static void configure(Subsystem drivetrain, HolonomicDrive drive, RobotConfig robotConfig) {
        AutoBuilder.configureCustom(
            path -> {
                if (robotConfig == null) {
                    return Commands.none().withName("Follow Path: " + path.name + " (no robot config)");
                }
                AutoConfig config = s_buildingConfig != null ? s_buildingConfig : AutoConfig.defaults();
                return new PositionFollowPathCommand(path, drive, robotConfig,
                    config.followerFor(path.name), config.loggingEnabled(), drivetrain);
            },
            drive::getPose,
            drive::resetPose,
            PathRun::shouldFlip,
            true);
    }

    /**
     * Builds an auto with the default settings ({@link AutoConfig#defaults()}); the same as
     * {@code new PathPlannerAuto(autoName)}.
     *
     * @param autoName the .auto file name in deploy/pathplanner/autos (without extension)
     */
    public static Command buildAuto(String autoName) {
        return buildAuto(autoName, AutoConfig.defaults());
    }

    /**
     * Builds an auto with its own settings, e.g. a per-path override.
     *
     * @param autoName the .auto file name in deploy/pathplanner/autos (without extension)
     * @param config   settings for this auto
     * @return the auto command, or a command that does nothing if the auto can't be loaded
     */
    public static synchronized Command buildAuto(String autoName, AutoConfig config) {
        s_buildingConfig = config;
        try {
            return new PathPlannerAuto(autoName);
        } catch (RuntimeException ex) {
            DriverStationErrors.reportError("Failed to load auto \"" + autoName + "\": " + ex, ex.getStackTrace());
            return Commands.none().withName("Auto: " + autoName + " (failed to load)");
        } finally {
            s_buildingConfig = null;
        }
    }

    /**
     * Registers named commands that take arguments, written in the PathPlanner GUI as part of the
     * name, e.g. {@code Block(3.0)} or {@code Bump(0, 0.5)}.
     * <p>
     * PathPlannerLib only looks named commands up by their full name, so this reads every auto
     * and path file (including event markers), and for each name with arguments whose base name
     * is given here, registers that full name with {@link NamedCommands}. A name already
     * registered in full is left alone. Each use gets a fresh command built from the arguments;
     * bad arguments are reported now, at startup, and that name is skipped.
     * <p>
     * Call before building any autos (and before {@link AutoBuilder#buildAutoChooser()}).
     *
     * @param commands factories by the name before the parentheses, e.g. "Block" for
     *                 {@code Block(3.0)}
     */
    public static void registerParameterizedCommands(Map<String, Function<NamedCommandArgs, Command>> commands) {
        // Every named command written with arguments, and the first file it's in.
        Map<String, String> names = new LinkedHashMap<>();
        collectFromFolder("autos", ".auto", names);
        collectFromFolder("paths", ".path", names);

        for (Map.Entry<String, String> entry : names.entrySet()) {
            String fullName = entry.getKey();
            if (NamedCommands.hasCommand(fullName)) {
                continue;
            }
            ParameterizedName parameterized = ParameterizedName.parse(fullName);
            Function<NamedCommandArgs, Command> factory = commands.get(parameterized.baseName());
            if (factory == null) {
                continue; // PathPlannerLib warns about unregistered names when the auto is built
            }
            NamedCommandArgs args = parameterized.toArgs(entry.getValue());
            try {
                // Build one now to check the arguments and find its requirements; each use then
                // builds a fresh one.
                Set<Subsystem> requirements = factory.apply(args).getRequirements();
                NamedCommands.registerCommand(fullName,
                    Commands.defer(() -> factory.apply(args), requirements).withName(fullName));
            } catch (IllegalArgumentException ex) {
                DriverStationErrors.reportError(ex.getMessage() + "; skipped", false);
            }
        }
    }

    private static void collectFromFolder(String folder, String extension, Map<String, String> names) {
        File[] files = new File(Filesystem.getDeployDirectory(), "pathplanner/" + folder).listFiles();
        if (files == null) {
            return;
        }
        for (File file : files) {
            String fileName = file.getName();
            if (!fileName.endsWith(extension)) {
                continue;
            }
            String where = fileName.substring(0, fileName.length() - extension.length());
            if (folder.equals("paths")) {
                where = where + " (path)";
            }
            try {
                JSONObject json = (JSONObject) new JSONParser().parse(Files.readString(file.toPath()));
                if (json.get("command") instanceof JSONObject command) {
                    collectNames(command, where, names);
                }
                if (json.get("eventMarkers") instanceof JSONArray markers) {
                    for (Object marker : markers) {
                        if (marker instanceof JSONObject markerJson
                                && markerJson.get("command") instanceof JSONObject command) {
                            collectNames(command, where, names);
                        }
                    }
                }
            } catch (Exception ex) {
                DriverStationErrors.reportWarning(
                    "Couldn't read " + folder + "/" + fileName + " for named commands: " + ex, false);
            }
        }
    }

    /** Collects named commands written with arguments from a command tree in an auto or path. */
    private static void collectNames(JSONObject commandJson, String where, Map<String, String> names) {
        Object type = commandJson.get("type");
        if (!(commandJson.get("data") instanceof JSONObject data)) {
            return;
        }
        if ("named".equals(type) && data.get("name") instanceof String name
                && ParameterizedName.parse(name) != null) {
            names.putIfAbsent(name, where);
        } else if (data.get("commands") instanceof JSONArray children) {
            for (Object child : children) {
                if (child instanceof JSONObject childJson) {
                    collectNames(childJson, where, names);
                }
            }
        }
    }
}
