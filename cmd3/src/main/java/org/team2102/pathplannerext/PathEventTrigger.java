package org.team2102.pathplannerext;

import java.util.HashMap;
import java.util.Map;
import java.util.function.BooleanSupplier;

import org.wpilib.command3.Trigger;

/**
 * A command3 trigger controlled by a path's event markers, by marker name: the command3 version
 * of PathPlannerLib's {@code EventTrigger}. Every marker sets its trigger, whether or not it also
 * has a command, so a marker can be just a name that robot code reacts to:
 * <pre>{@code
 * new PathEventTrigger("Intake").whileTrue(intake.intakeCommand());   // a zone named "Intake"
 * new PathEventTrigger("Shoot").onTrue(shooter.shootCommand());       // a point marker
 * }</pre>
 * <ul>
 *   <li>A <b>point</b> marker makes the trigger true for one scheduler loop when the robot's
 *       progress along the path passes it, so {@code onTrue} runs once.</li>
 *   <li>A <b>zone</b> makes it true while the robot is inside the zone (by progress along the
 *       path), so {@code whileTrue} runs for the length of the zone. It goes false when the robot
 *       leaves the zone, or when the path ends or is cancelled.</li>
 * </ul>
 * Commands started by a trigger are scheduled on their own, not as part of the path command, so
 * they can require any mechanism except the drivetrain. Being a {@link Trigger}, it combines with
 * other conditions, e.g. {@code new PathEventTrigger("ShootZone").and(shooter::isReady)}.
 * <p>
 * Create these where other global bindings are made (e.g. RobotContainer's constructor). A
 * trigger created inside an opmode or a command only lasts as long as that opmode or command.
 * Like all triggers, it is checked at the start of each scheduler loop, so it reacts one loop
 * (20 ms) after the marker is reached.
 */
public class PathEventTrigger extends Trigger {
    /** Point markers passed, by name: each pass adds one. */
    private static final Map<String, Long> s_pointCounts = new HashMap<>();
    /** Zones the robot is inside, by name (a count, in case zones with the same name overlap). */
    private static final Map<String, Integer> s_activeZones = new HashMap<>();

    /**
     * @param name the marker name, as written in the PathPlanner GUI
     */
    public PathEventTrigger(String name) {
        super(new Condition(name));
    }

    /** The robot passed a point marker named {@code name}. */
    static void firePoint(String name) {
        s_pointCounts.merge(name, 1L, Long::sum);
    }

    /** The robot entered a zone named {@code name}. */
    static void enterZone(String name) {
        s_activeZones.merge(name, 1, Integer::sum);
    }

    /** The robot left a zone named {@code name} (or the path ended while inside it). */
    static void exitZone(String name) {
        s_activeZones.computeIfPresent(name, (key, count) -> count > 1 ? count - 1 : null);
    }

    /**
     * True while inside a zone with the name; also true once (the next time it's checked) after
     * each pass of a point marker with the name. Each trigger keeps its own count of the passes
     * it has seen, so every trigger with the name sees every pass exactly once.
     */
    private static final class Condition implements BooleanSupplier {
        private final String m_name;
        private long m_pointsSeen;

        Condition(String name) {
            m_name = name;
            m_pointsSeen = s_pointCounts.getOrDefault(name, 0L);
        }

        @Override
        public boolean getAsBoolean() {
            long points = s_pointCounts.getOrDefault(m_name, 0L);
            boolean newPoint = points != m_pointsSeen;
            m_pointsSeen = points;
            return newPoint || s_activeZones.containsKey(m_name);
        }
    }
}
