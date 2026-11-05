package org.team2102.pathplannerext;

import java.util.Map;
import java.util.Objects;
import java.util.concurrent.ConcurrentHashMap;
import java.util.function.Function;

import org.wpilib.driverstation.DriverStationErrors;

/**
 * The heading overrides available to paths, by zone name. Works like PathPlanner's
 * {@code NamedCommands}: register overrides once at startup, then any event-marker <b>zone</b> in
 * the PathPlanner GUI whose name matches takes over the robot's heading while the robot is inside
 * it (see {@link HeadingOverride}).
 * <pre>{@code
 * // Face the hub, leading for the robot's velocity, while inside any zone named "AimHub"
 * HeadingOverrides.register("AimHub", context -> shooter.aimHeading(context.pose(), context.fieldVelocity()));
 *
 * // Zones written with arguments, e.g. "Face(90)" in the GUI
 * HeadingOverrides.registerParameterized("Face",
 *     args -> context -> Rotation2d.fromDegrees(args.getDouble(0)));
 * }</pre>
 * A zone covering the whole path (first waypoint to last) overrides the heading for all of it.
 * Zone names that aren't registered are ordinary event zones and don't affect the heading. If two
 * override zones overlap, the one that starts later wins while the robot is inside both, and a
 * warning is reported when the path starts.
 * <p>
 * Zones also keep working as ordinary event markers: a zone's command (if it has one) and its
 * {@code EventTrigger} still run as usual, so one zone can both aim and run a command.
 */
public final class HeadingOverrides {
    private static final Map<String, HeadingOverride> s_overrides = new ConcurrentHashMap<>();
    private static final Map<String, Function<NamedCommandArgs, HeadingOverride>> s_parameterized =
        new ConcurrentHashMap<>();

    private HeadingOverrides() {}

    /**
     * Registers an override for zones with exactly this name.
     *
     * @param zoneName the zone name as written in the GUI
     * @param override the override
     */
    public static void register(String zoneName, HeadingOverride override) {
        s_overrides.put(Objects.requireNonNull(zoneName), Objects.requireNonNull(override));
    }

    /**
     * Registers an override for zones written with arguments, e.g. {@code Face(90)} for base name
     * {@code Face}. The factory is called with the arguments each time a path with such a zone
     * starts; it may throw {@link IllegalArgumentException} for bad arguments (the
     * {@link NamedCommandArgs} getters do), which is reported and the zone ignored.
     *
     * @param baseName the name before the parentheses
     * @param factory  makes the override from the zone's arguments
     */
    public static void registerParameterized(String baseName, Function<NamedCommandArgs, HeadingOverride> factory) {
        s_parameterized.put(Objects.requireNonNull(baseName), Objects.requireNonNull(factory));
    }

    /** True if a zone with this name would override the heading. */
    public static boolean has(String zoneName) {
        if (s_overrides.containsKey(zoneName)) {
            return true;
        }
        ParameterizedName parameterized = ParameterizedName.parse(zoneName);
        return parameterized != null && s_parameterized.containsKey(parameterized.baseName());
    }

    /** Removes all registered overrides (mainly for tests). */
    public static void clear() {
        s_overrides.clear();
        s_parameterized.clear();
    }

    /**
     * The override for a zone name: registered under the full name, or else a parameterized
     * override for the part before the parentheses, given the zone's arguments.
     *
     * @param zoneName the zone name as written in the GUI
     * @param pathName the path the zone is on, for error messages
     * @return the override, or null if the name isn't registered (or its arguments are bad, which
     *         is reported)
     */
    static HeadingOverride resolve(String zoneName, String pathName) {
        HeadingOverride override = s_overrides.get(zoneName);
        if (override != null) {
            return override;
        }
        ParameterizedName parameterized = ParameterizedName.parse(zoneName);
        if (parameterized == null) {
            return null;
        }
        Function<NamedCommandArgs, HeadingOverride> factory = s_parameterized.get(parameterized.baseName());
        if (factory == null) {
            return null;
        }
        try {
            return factory.apply(parameterized.toArgs("path " + pathName));
        } catch (IllegalArgumentException ex) {
            DriverStationErrors.reportError(ex.getMessage() + "; heading override zone ignored", false);
            return null;
        }
    }
}
