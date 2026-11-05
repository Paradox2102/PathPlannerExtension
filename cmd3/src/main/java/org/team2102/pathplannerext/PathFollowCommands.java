package org.team2102.pathplannerext;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.Supplier;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

/**
 * command3 commands that follow PathPlanner paths with {@link PositionPathFollower}. The path
 * following itself is in {@link PathRun}, shared with the command2 version.
 */
public final class PathFollowCommands {
    private PathFollowCommands() {}

    /** True when paths should be flipped to the red side of the field. */
    public static boolean shouldFlip() {
        return PathRun.shouldFlip();
    }

    /**
     * Creates a command that follows a path.
     *
     * @param mechanism   the drivetrain's mechanism (the command requires it)
     * @param drive       the drivetrain
     * @param path        the path, as drawn for the blue alliance
     * @param robotConfig PathPlanner robot config, used to generate the speed profile
     * @param config      follower tuning
     * @param logging     true to write a CSV log file for this run (see {@link PathLogger})
     */
    public static Command followPath(
            Mechanism mechanism,
            HolonomicDrive drive,
            PathPlannerPath path,
            RobotConfig robotConfig,
            PositionPathFollower.Config config,
            boolean logging) {
        return followPath(mechanism, drive, path, robotConfig, config, logging, List.of());
    }

    /**
     * Creates a command that follows a path and runs its event markers.
     * <p>
     * Each marker's command starts when the robot's progress along the path reaches the marker,
     * so a delayed or blocked robot runs it where it was placed, not when the clock says. Marker
     * commands run alongside the path (so they can't require the drivetrain); a zone marker's
     * command is cancelled when progress reaches the zone's end, and any marker command still
     * running when the path ends is cancelled.
     * <p>
     * Every marker also sets its {@link PathEventTrigger} (by marker name), whether or not it has
     * a command: point markers fire it once, zones hold it true while the robot is inside. A zone
     * whose name is registered with {@link HeadingOverrides} also takes over the robot's heading
     * while the robot is inside it.
     *
     * @param mechanism   the drivetrain's mechanism (the command requires it)
     * @param drive       the drivetrain
     * @param path        the path, as drawn for the blue alliance
     * @param robotConfig PathPlanner robot config, used to generate the speed profile
     * @param config      follower tuning
     * @param logging     true to write a CSV log file for this run (see {@link PathLogger})
     * @param events      the path's event markers
     */
    public static Command followPath(
            Mechanism mechanism,
            HolonomicDrive drive,
            PathPlannerPath path,
            RobotConfig robotConfig,
            PositionPathFollower.Config config,
            boolean logging,
            List<PathEvent> events) {
        // The current run, so cancelling can close it, and the zones the robot is inside, so
        // cancelling can clear their triggers.
        final AtomicReference<PathRun> current = new AtomicReference<>();
        final List<String> activeZones = new ArrayList<>();
        // Zones can also override the heading (see HeadingOverrides).
        final List<PathRun.Zone> zones = new ArrayList<>();
        for (PathEvent event : events) {
            if (event.isZone()) {
                zones.add(new PathRun.Zone(event.name(), event.position(), event.endPosition()));
            }
        }

        return mechanism.run(coroutine -> {
            PathRun run = new PathRun(drive, path, robotConfig, config, logging, zones);
            current.set(run);

            // Too far from the start: hold still (so the rest of the auto doesn't run either)
            // and let the drivers decide.
            if (!run.start()) {
                while (true) {
                    run.holdStill();
                    coroutine.yield();
                }
            }

            // Where along the path (m) each marker starts and, for zones, ends.
            List<PathPoint> points = run.getActivePath().getAllPathPoints();
            int eventCount = events.size();
            double[] eventStart = new double[eventCount];
            double[] eventEnd = new double[eventCount];
            for (int i = 0; i < eventCount; i++) {
                PathEvent event = events.get(i);
                eventStart[i] = PathRun.distanceAt(points, event.position());
                eventEnd[i] = event.isZone() ? PathRun.distanceAt(points, event.endPosition()) : Double.POSITIVE_INFINITY;
            }
            boolean[] eventStarted = new boolean[eventCount];
            boolean[] inZone = new boolean[eventCount];
            Command[] eventCommands = new Command[eventCount];
            run.openLog(markerLines(events, eventStart));

            while (!run.isFinished()) {
                run.update();

                // Event markers: start each command (and set its trigger) when progress reaches its
                // marker; cancel a zone's command (and clear its trigger) when progress reaches
                // the zone's end.
                double progressDistance = run.getProgressDistance();
                for (int i = 0; i < eventCount; i++) {
                    PathEvent event = events.get(i);
                    if (!eventStarted[i] && progressDistance >= eventStart[i]) {
                        eventStarted[i] = true;
                        if (!event.isZone()) {
                            PathEventTrigger.firePoint(event.name());
                        }
                        if (progressDistance < eventEnd[i]) {
                            if (event.isZone()) {
                                PathEventTrigger.enterZone(event.name());
                                activeZones.add(event.name());
                                inZone[i] = true;
                            }
                            Supplier<Command> factory = event.command();
                            if (factory != null) {
                                eventCommands[i] = factory.get();
                                coroutine.fork(eventCommands[i]);
                            }
                        }
                    }
                    if (progressDistance >= eventEnd[i]) {
                        if (inZone[i]) {
                            PathEventTrigger.exitZone(event.name());
                            activeZones.remove(event.name());
                            inZone[i] = false;
                        }
                        if (eventCommands[i] != null) {
                            Scheduler.getDefault().cancel(eventCommands[i]);
                            eventCommands[i] = null;
                        }
                    }
                }

                coroutine.yield();
            }

            exitZones(activeZones);
            run.end(false);
            current.set(null);
        }).whenCanceled(() -> {
            exitZones(activeZones);
            PathRun run = current.getAndSet(null);
            if (run != null) {
                run.end(true);
            }
        }).named("Follow Path: " + path.name);
    }

    /** Clears the triggers of zones the robot is still inside (the path ended or was cancelled). */
    private static void exitZones(List<String> activeZones) {
        for (String name : activeZones) {
            PathEventTrigger.exitZone(name);
        }
        activeZones.clear();
    }

    /** One line per marker for the log, e.g. "Bump(0.5, 0) at 5.75 m". */
    private static List<String> markerLines(List<PathEvent> events, double[] eventStart) {
        List<String> lines = new ArrayList<>();
        for (int i = 0; i < events.size(); i++) {
            PathEvent event = events.get(i);
            lines.add(String.format(Locale.ROOT, "%s at %.2f m%s%s", event.name(), eventStart[i],
                event.isZone() ? " (zone)" : "", event.command() == null ? " (no command)" : ""));
        }
        return lines;
    }
}
