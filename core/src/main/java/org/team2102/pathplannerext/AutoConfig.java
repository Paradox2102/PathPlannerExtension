package org.team2102.pathplannerext;

import java.util.HashMap;
import java.util.Map;
import java.util.Objects;
import java.util.function.UnaryOperator;

/**
 * Settings for running a PathPlanner auto. Immutable: every "with" method returns a new copy, so
 * changing the settings for one auto can never affect another.
 * <p>
 * There are three layers, each applied on top of the one before:
 * <ol>
 *   <li><b>Robot defaults</b>, set once at startup with {@link #setDefaults}. Until then they are
 *       the built-in values ({@link #builtIn()}).</li>
 *   <li><b>Per-auto settings</b>: {@link #defaults()} plus "with" calls, passed to one auto.</li>
 *   <li><b>Per-path overrides</b>: {@link #withPathOverride}, for one path within that auto.</li>
 * </ol>
 * Setting the robot defaults, e.g. in the RobotContainer constructor:
 * <pre>{@code
 * AutoConfig.setDefaults(AutoConfig.builtIn()
 *     .withFollower(f -> f.withCrossTrackKp(5.0).withBrakingDecel(3.0)));
 * }</pre>
 * Changing settings for one auto:
 * <pre>{@code
 * AutoConfig.defaults()
 *     .withFollower(f -> f.withEndZoneDistance(0.08))                     // every path in the auto
 *     .withPathOverride("ToSpeaker", f -> f.withPositionTolerance(0.02))  // just this path
 *     .withLogging(true);
 * }</pre>
 * Path names are the .path file names in deploy/pathplanner/paths (without extension).
 */
public final class AutoConfig {
    private static final AutoConfig kBuiltIn =
        new AutoConfig(PositionPathFollower.Config.builtIn(), Map.of(), false);

    private static volatile AutoConfig s_defaults = kBuiltIn;

    private final PositionPathFollower.Config m_follower;
    private final Map<String, UnaryOperator<PositionPathFollower.Config>> m_pathOverrides;
    private final boolean m_logging;

    private AutoConfig(
            PositionPathFollower.Config follower,
            Map<String, UnaryOperator<PositionPathFollower.Config>> pathOverrides,
            boolean logging) {
        m_follower = follower;
        m_pathOverrides = Map.copyOf(pathOverrides);
        m_logging = logging;
    }

    /** The built-in settings: built-in follower tuning, no per-path overrides, logging on. */
    public static AutoConfig builtIn() {
        return kBuiltIn;
    }

    /**
     * The robot's default settings: what {@link #setDefaults} last set, or {@link #builtIn()} if it
     * hasn't been called. Used by every auto that doesn't pass its own settings.
     */
    public static AutoConfig defaults() {
        return s_defaults;
    }

    /**
     * Sets the robot's default settings, used by every auto from now on. Call it once at startup
     * (e.g. in the RobotContainer constructor), before any auto opmodes are created: an auto that
     * has already been built keeps the settings it was built with.
     *
     * @param defaults the new defaults, usually {@code AutoConfig.builtIn().withFollower(...)}
     */
    public static void setDefaults(AutoConfig defaults) {
        s_defaults = Objects.requireNonNull(defaults);
    }

    /**
     * Changes the follower settings for every path in the auto.
     *
     * @param change receives the current follower settings and returns the changed ones,
     *               e.g. {@code f -> f.withCrossTrackKp(4.0)}
     */
    public AutoConfig withFollower(UnaryOperator<PositionPathFollower.Config> change) {
        return new AutoConfig(change.apply(m_follower), m_pathOverrides, m_logging);
    }

    /**
     * Changes the follower settings for one path only. Calling this again for the same path
     * replaces its earlier override.
     *
     * @param pathName the .path file name (without extension)
     * @param change   receives the auto's follower settings and returns the changed ones for this path
     */
    public AutoConfig withPathOverride(String pathName, UnaryOperator<PositionPathFollower.Config> change) {
        Map<String, UnaryOperator<PositionPathFollower.Config>> overrides = new HashMap<>(m_pathOverrides);
        overrides.put(pathName, change);
        return new AutoConfig(m_follower, overrides, m_logging);
    }

    /** Turns the per-path CSV logging on or off. */
    public AutoConfig withLogging(boolean enabled) {
        return new AutoConfig(m_follower, m_pathOverrides, enabled);
    }

    /** The follower settings to use for a path: the auto-wide settings plus any override for that path. */
    public PositionPathFollower.Config followerFor(String pathName) {
        UnaryOperator<PositionPathFollower.Config> override = m_pathOverrides.get(pathName);
        return override != null ? override.apply(m_follower) : m_follower;
    }

    /** True if path runs should write CSV log files. */
    public boolean loggingEnabled() {
        return m_logging;
    }
}
