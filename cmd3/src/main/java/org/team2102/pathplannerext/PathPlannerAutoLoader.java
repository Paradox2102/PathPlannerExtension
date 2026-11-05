package org.team2102.pathplannerext;

import static org.wpilib.units.Units.Seconds;

import java.io.File;
import java.lang.reflect.Method;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.function.Function;
import java.util.function.Supplier;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;

import org.json.simple.JSONArray;
import org.json.simple.JSONObject;
import org.json.simple.parser.JSONParser;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.ParallelGroupBuilder;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Filesystem;

/**
 * Builds command3 commands from PathPlanner {@code .auto} files, replacing PathPlannerLib's
 * command2-only AutoBuilder. Supports the same command types as the PathPlanner GUI: path,
 * named, wait, sequential, parallel, race and deadline groups, plus "Reset Odom".
 * <p>
 * Named commands are looked up by name; a missing name logs a warning and does nothing, like
 * PathPlanner does. Named commands can also take arguments, written in the PathPlanner GUI as part
 * of the name, e.g. {@code Block(3.0)} or {@code Bump(0, 0.5)}: if no command is registered under
 * the full name, the part before the parentheses is looked up among the parameterized commands and
 * given the comma-separated arguments (see {@link NamedCommandArgs}).
 */
public final class PathPlannerAutoLoader {
    private final Mechanism m_mechanism;
    private final HolonomicDrive m_drive;
    private final RobotConfig m_robotConfig;
    private final Map<String, Supplier<Command>> m_namedCommands;
    private final Map<String, Function<NamedCommandArgs, Command>> m_parameterizedCommands;
    private String m_buildingAuto = "";

    /**
     * Creates a loader using the robot config from the PathPlanner GUI settings
     * (deploy/pathplanner/settings.json). If that can't be loaded, the error is reported and every
     * auto it builds does nothing.
     *
     * @param mechanism      the drivetrain's mechanism (path and Reset Odom commands require it)
     * @param drive          the drivetrain
     * @param namedCommands  commands available to "named" blocks in autos, by name
     */
    public static PathPlannerAutoLoader fromGuiSettings(
            Mechanism mechanism,
            HolonomicDrive drive,
            Map<String, Supplier<Command>> namedCommands) {
        return fromGuiSettings(mechanism, drive, namedCommands, Map.of());
    }

    /**
     * Like {@link #fromGuiSettings(Mechanism, HolonomicDrive, Map)}, also with named commands that
     * take arguments.
     *
     * @param mechanism              the drivetrain's mechanism (path and Reset Odom commands require it)
     * @param drive                  the drivetrain
     * @param namedCommands          commands available to "named" blocks in autos, by name
     * @param parameterizedCommands  commands that take arguments, by the name before the
     *                               parentheses, e.g. "Block" for {@code Block(3.0)}
     */
    public static PathPlannerAutoLoader fromGuiSettings(
            Mechanism mechanism,
            HolonomicDrive drive,
            Map<String, Supplier<Command>> namedCommands,
            Map<String, Function<NamedCommandArgs, Command>> parameterizedCommands) {
        RobotConfig robotConfig = null;
        try {
            robotConfig = RobotConfig.fromGUISettings();
        } catch (Exception ex) {
            DriverStationErrors.reportError(
                "Failed to load PathPlanner robot config (settings.json): " + ex, ex.getStackTrace());
        }
        return new PathPlannerAutoLoader(mechanism, drive, robotConfig, namedCommands, parameterizedCommands);
    }

    /**
     * @param mechanism      the drivetrain's mechanism (path and Reset Odom commands require it)
     * @param drive          the drivetrain
     * @param robotConfig    PathPlanner robot config (from the GUI settings); if null, every auto
     *                       built does nothing
     * @param namedCommands  commands available to "named" blocks in autos, by name
     */
    public PathPlannerAutoLoader(
            Mechanism mechanism,
            HolonomicDrive drive,
            RobotConfig robotConfig,
            Map<String, Supplier<Command>> namedCommands) {
        this(mechanism, drive, robotConfig, namedCommands, Map.of());
    }

    /**
     * @param mechanism              the drivetrain's mechanism (path and Reset Odom commands require it)
     * @param drive                  the drivetrain
     * @param robotConfig            PathPlanner robot config (from the GUI settings); if null,
     *                               every auto built does nothing
     * @param namedCommands          commands available to "named" blocks in autos, by name
     * @param parameterizedCommands  commands that take arguments, by the name before the
     *                               parentheses, e.g. "Block" for {@code Block(3.0)}
     */
    public PathPlannerAutoLoader(
            Mechanism mechanism,
            HolonomicDrive drive,
            RobotConfig robotConfig,
            Map<String, Supplier<Command>> namedCommands,
            Map<String, Function<NamedCommandArgs, Command>> parameterizedCommands) {
        m_mechanism = mechanism;
        m_drive = drive;
        m_robotConfig = robotConfig;
        m_namedCommands = namedCommands;
        m_parameterizedCommands = parameterizedCommands;
    }

    /**
     * Builds the command for an auto.
     *
     * @param autoName the .auto file name in deploy/pathplanner/autos (without extension)
     * @param config   settings for this auto (use {@link AutoConfig#defaults()} if nothing special)
     * @return the auto command, or a command that just reports the error if the file can't be loaded
     */
    public Command buildAuto(String autoName, AutoConfig config) {
        if (m_robotConfig == null) {
            return Command.noRequirements(coroutine -> {}).named("Auto: " + autoName + " (no robot config)");
        }
        m_buildingAuto = autoName;
        try {
            File file = new File(Filesystem.getDeployDirectory(), "pathplanner/autos/" + autoName + ".auto");
            JSONObject autoJson = (JSONObject) new JSONParser().parse(Files.readString(file.toPath()));
            JSONObject commandJson = (JSONObject) autoJson.get("command");

            Command body = fromJson(commandJson, config);

            boolean resetOdom = Boolean.TRUE.equals(autoJson.get("resetOdom"));
            // Only the first path is needed: its start is where odometry is reset to.
            PathPlannerPath first = resetOdom ? firstPath(commandJson) : null;
            if (first != null) {
                IdealStartingState ideal = first.getIdealStartingState();
                Pose2d startPose = new Pose2d(
                    first.getPoint(0).position,
                    ideal != null ? ideal.rotation() : first.getInitialHeading());
                Command reset = m_mechanism.run(coroutine ->
                    m_drive.resetPose(
                        PathFollowCommands.shouldFlip() ? FlippingUtil.flipFieldPose(startPose) : startPose)
                ).named("Reset Odometry");
                return Command.sequence(reset, body).named("Auto: " + autoName);
            }
            return Command.sequence(body).named("Auto: " + autoName);
        } catch (Exception e) {
            DriverStationErrors.reportError("Failed to load auto \"" + autoName + "\": " + e, e.getStackTrace());
            return Command.noRequirements(coroutine -> {}).named("Auto: " + autoName + " (failed to load)");
        }
    }

    private Command fromJson(JSONObject commandJson, AutoConfig config) throws Exception {
        String type = (String) commandJson.get("type");
        JSONObject data = (JSONObject) commandJson.get("data");
        return switch (type) {
            case "path" -> {
                String pathName = (String) data.get("pathName");
                PathPlannerPath path = loadPath(pathName);
                yield PathFollowCommands.followPath(
                    m_mechanism, m_drive, path, m_robotConfig, config.followerFor(pathName), config.loggingEnabled(),
                    loadEvents(pathName, config));
            }
            case "named" -> named((String) data.get("name"));
            case "wait" -> Command.waitFor(Seconds.of(waitTime(data))).named("Wait " + waitTime(data) + "s");
            case "sequential" -> {
                Command[] children = children(data, config);
                yield children.length == 0 ? empty() : Command.sequence(children).named("Sequence");
            }
            case "parallel" -> {
                Command[] children = children(data, config);
                yield children.length == 0 ? empty() : Command.parallel(children).named("Parallel");
            }
            case "race" -> {
                Command[] children = children(data, config);
                yield children.length == 0 ? empty() : Command.race(children).named("Race");
            }
            case "deadline" -> {
                // The first command is the deadline; the rest are cancelled when it finishes.
                Command[] children = children(data, config);
                if (children.length == 0) {
                    yield empty();
                }
                var builder = new ParallelGroupBuilder().requiring(children[0]);
                for (int i = 1; i < children.length; i++) {
                    builder = builder.optional(children[i]);
                }
                yield builder.named("Deadline");
            }
            default -> empty();
        };
    }

    /**
     * Loads a path like {@code PathPlannerPath.fromPathFile}, but without its event markers.
     * <p>
     * PathPlannerLib turns event markers into command2 commands while loading a path, which fails
     * (NoClassDefFoundError) in a command3-only project. So the markers are removed from the JSON
     * before PathPlannerLib parses it, and we handle them ourselves ({@link #loadEvents}).
     * PathPlannerLib's JSON parser is private, so it is called by reflection.
     */
    @SuppressWarnings("unchecked") // json-simple's JSONObject is a raw Map
    static PathPlannerPath loadPath(String pathName) throws Exception {
        File file = new File(Filesystem.getDeployDirectory(), "pathplanner/paths/" + pathName + ".path");
        JSONObject json = (JSONObject) new JSONParser().parse(Files.readString(file.toPath()));
        String version = String.valueOf(json.get("version"));
        if (!version.startsWith("2025")) {
            throw new IllegalStateException(
                pathName + ".path is version " + version + "; this loader expects 2025.x path files");
        }
        json.put("eventMarkers", new JSONArray());
        PathPlannerPath path = (PathPlannerPath) pathFromJson().invoke(null, json);
        path.name = pathName;
        return path;
    }

    private static Method s_pathFromJson;

    private static synchronized Method pathFromJson() throws NoSuchMethodException {
        if (s_pathFromJson == null) {
            Method method = PathPlannerPath.class.getDeclaredMethod("fromJson", JSONObject.class);
            method.setAccessible(true);
            s_pathFromJson = method;
        }
        return s_pathFromJson;
    }

    /**
     * Reads a path's event markers from its .path file. (PathPlannerLib also reads them, but builds
     * command2 commands; we build command3 ones the same way as commands in autos, including named
     * commands with arguments.) Each marker's command is built fresh each time the path runs.
     * <p>
     * Each marker command is also built once here, while the auto loads, so problems show up at
     * startup rather than mid-auto: unknown named commands are reported then, and a marker command
     * that requires the drivetrain mechanism is reported as an error and dropped (running it would
     * interrupt the path that triggered it). The marker itself is kept, so its name still works with
     * {@link PathEventTrigger}.
     */
    private List<PathEvent> loadEvents(String pathName, AutoConfig config) throws Exception {
        File file = new File(Filesystem.getDeployDirectory(), "pathplanner/paths/" + pathName + ".path");
        JSONObject pathJson = (JSONObject) new JSONParser().parse(Files.readString(file.toPath()));
        Object markers = pathJson.get("eventMarkers");
        List<PathEvent> events = new ArrayList<>();
        if (!(markers instanceof JSONArray list)) {
            return events;
        }
        String autoName = m_buildingAuto;
        for (Object item : list) {
            JSONObject marker = (JSONObject) item;
            String name = String.valueOf(marker.get("name"));
            double position = ((Number) marker.get("waypointRelativePos")).doubleValue();
            Object end = marker.get("endWaypointRelativePos");
            double endPosition = end instanceof Number number ? number.doubleValue() : Double.NaN;
            JSONObject commandJson = marker.get("command") instanceof JSONObject json ? json : null;
            Supplier<Command> factory = null;
            if (commandJson != null && requiresDrivetrain(commandJson, config, autoName, pathName, name)) {
                DriverStationErrors.reportError(String.format(
                    "PathPlanner auto \"%s\": event marker \"%s\" on path %s runs a command that requires "
                        + "the drivetrain (%s). Marker commands run while the path is driving, so this would "
                        + "interrupt the path; the marker's command is skipped. Put drivetrain commands "
                        + "between paths in the auto instead.",
                    autoName, name, pathName, m_mechanism.getName()), false);
                commandJson = null;
            }
            if (commandJson != null) {
                JSONObject markerCommandJson = commandJson;
                factory = () -> {
                    m_buildingAuto = autoName + " / " + pathName + " marker \"" + name + "\"";
                    try {
                        return fromJson(markerCommandJson, config);
                    } catch (Exception ex) {
                        DriverStationErrors.reportError(
                            "Event marker \"" + name + "\" on path " + pathName + ": " + ex, false);
                        return empty();
                    }
                };
            }
            events.add(new PathEvent(name, position, endPosition, factory));
        }
        m_buildingAuto = autoName;
        return events;
    }

    /**
     * Builds a marker's command once (and throws it away) to check whether it requires the
     * drivetrain mechanism. Building it also reports any unknown named commands in it now, at
     * startup. A command that fails to build is left for the run-time factory to report.
     */
    private boolean requiresDrivetrain(
            JSONObject commandJson, AutoConfig config, String autoName, String pathName, String markerName) {
        m_buildingAuto = autoName + " / " + pathName + " marker \"" + markerName + "\"";
        try {
            Command probe = fromJson(commandJson, config);
            return probe.requires(m_mechanism);
        } catch (Exception ex) {
            return false;
        } finally {
            m_buildingAuto = autoName;
        }
    }

    private Command[] children(JSONObject data, AutoConfig config) throws Exception {
        JSONArray list = (JSONArray) data.get("commands");
        Command[] commands = new Command[list.size()];
        for (int i = 0; i < list.size(); i++) {
            commands[i] = fromJson((JSONObject) list.get(i), config);
        }
        return commands;
    }

    private Command named(String name) {
        Supplier<Command> supplier = m_namedCommands.get(name);
        if (supplier != null) {
            return supplier.get();
        }

        // Not registered under the full name: try "Name(arg, arg, ...)".
        ParameterizedName parameterized = ParameterizedName.parse(name);
        if (parameterized != null) {
            Function<NamedCommandArgs, Command> factory = m_parameterizedCommands.get(parameterized.baseName());
            if (factory != null) {
                try {
                    return factory.apply(parameterized.toArgs(m_buildingAuto));
                } catch (IllegalArgumentException ex) {
                    DriverStationErrors.reportError(ex.getMessage() + "; skipped", false);
                    return empty();
                }
            }
        }

        DriverStationErrors.reportWarning(
            "PathPlanner auto \"" + m_buildingAuto + "\" uses named command \"" + name
                + "\", which is not registered", false);
        return empty();
    }

    private static double waitTime(JSONObject data) {
        Object value = data.get("waitTime");
        if (value instanceof JSONObject expression) {
            value = expression.get("val");
        }
        return ((Number) value).doubleValue();
    }

    private static Command empty() {
        return Command.noRequirements(coroutine -> {}).named("None");
    }

    /** The first path in the auto (depth first, in the order the GUI lists them), or null if none. */
    private static PathPlannerPath firstPath(JSONObject commandJson) throws Exception {
        String type = (String) commandJson.get("type");
        JSONObject data = (JSONObject) commandJson.get("data");
        if ("path".equals(type)) {
            return loadPath((String) data.get("pathName"));
        }
        if (data != null && data.get("commands") instanceof JSONArray list) {
            for (Object child : list) {
                PathPlannerPath path = firstPath((JSONObject) child);
                if (path != null) {
                    return path;
                }
            }
        }
        return null;
    }
}
