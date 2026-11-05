package org.team2102.pathplannerext;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.events.EventScheduler;
import com.pathplanner.lib.path.EventMarker;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;

import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.driverstation.DriverStationErrors;

/**
 * A command2 command that follows a PathPlanner path with {@link PositionPathFollower}: by the
 * robot's position along the path, not by the clock. The path following itself is in
 * {@link PathRun}, shared with the command3 version.
 * <p>
 * Event markers run through PathPlannerLib's own {@link EventScheduler}, exactly as with
 * PathPlannerLib's FollowPathCommand (marker commands, zones, and {@code EventTrigger}s all
 * work), except that markers are reached by the robot's progress along the path: a delayed or
 * blocked robot runs them where they were placed. Like FollowPathCommand, this command requires
 * the subsystems its marker commands require. A zone whose name is registered with
 * {@link HeadingOverrides} also takes over the robot's heading while the robot is inside it.
 * <p>
 * Usually created for you by {@link PositionAutoBuilder}; it can also be used directly.
 */
public class PositionFollowPathCommand extends Command {
    private final PathRun m_run;
    private final EventScheduler m_eventScheduler = new EventScheduler();
    private boolean m_following;

    /**
     * @param path         the path, as drawn for the blue alliance
     * @param drive        the drivetrain
     * @param robotConfig  PathPlanner robot config, used to generate the speed profile
     * @param config       follower tuning
     * @param logging      true to write a CSV log file for each run (see {@link PathLogger})
     * @param requirements the drivetrain subsystem (and anything else the command must own)
     */
    public PositionFollowPathCommand(
            PathPlannerPath path,
            HolonomicDrive drive,
            RobotConfig robotConfig,
            PositionPathFollower.Config config,
            boolean logging,
            Subsystem... requirements) {
        m_run = new PathRun(drive, path, robotConfig, config, logging, zones(path));
        checkMarkerRequirements(path, requirements);
        addRequirements(requirements);
        addRequirements(EventScheduler.getSchedulerRequirements(path));
        setName("Follow Path: " + path.name);
    }

    @Override
    public void initialize() {
        // If the robot is too far from the start, start() reports it and the command holds the
        // robot still without finishing (so the rest of the auto doesn't run either).
        m_following = m_run.start();
        if (m_following) {
            m_eventScheduler.initialize(m_run.getTrajectory());
            m_run.openLog(markerLines(m_run.getActivePath()));
        }
    }

    @Override
    public void execute() {
        if (!m_following) {
            m_run.holdStill();
            return;
        }
        m_run.update();
        // Events are scheduled by trajectory time; give it the time at the robot's progress point.
        m_eventScheduler.execute(m_run.getProgressTime());
    }

    @Override
    public boolean isFinished() {
        return m_following && m_run.isFinished();
    }

    @Override
    public void end(boolean interrupted) {
        if (m_following) {
            m_eventScheduler.end();
        }
        m_run.end(interrupted);
    }

    /** The path's event-marker zones, for heading overrides (see {@link HeadingOverrides}). */
    private static List<PathRun.Zone> zones(PathPlannerPath path) {
        List<PathRun.Zone> zones = new ArrayList<>();
        for (EventMarker marker : path.getEventMarkers()) {
            if (marker.endPosition() >= 0.0) {
                zones.add(new PathRun.Zone(marker.triggerName(), marker.position(), marker.endPosition()));
            }
        }
        return zones;
    }

    /**
     * Reports an error for each event marker whose command requires one of this command's own
     * requirements (normally the drivetrain). Marker commands run inside this command while it is
     * driving, so such a command would fight the path follower for the drivetrain. Reported when
     * the command is created (normally when the auto is built at startup), not mid-auto.
     */
    private static void checkMarkerRequirements(PathPlannerPath path, Subsystem... requirements) {
        for (EventMarker marker : path.getEventMarkers()) {
            Command command = marker.command();
            if (command == null) {
                continue;
            }
            for (Subsystem subsystem : requirements) {
                if (command.getRequirements().contains(subsystem)) {
                    DriverStationErrors.reportError(String.format(Locale.ROOT,
                        "Event marker \"%s\" on path %s runs command \"%s\", which requires %s. Marker "
                            + "commands run while the path is driving, so it would fight the path follower "
                            + "for the drivetrain. Put drivetrain commands between paths in the auto instead.",
                        marker.triggerName(), path.name, command.getName(), subsystem.getName()), false);
                    break;
                }
            }
        }
    }

    /** One line per marker for the log, e.g. "Bump(0.5, 0) at 5.75 m". */
    private static List<String> markerLines(PathPlannerPath path) {
        List<PathPoint> points = path.getAllPathPoints();
        List<String> lines = new ArrayList<>();
        for (EventMarker marker : path.getEventMarkers()) {
            boolean zone = marker.endPosition() >= 0.0;
            lines.add(String.format(Locale.ROOT, "%s at %.2f m%s%s", marker.triggerName(),
                PathRun.distanceAt(points, marker.position()),
                zone ? " (zone)" : "", marker.command() == null ? " (no command)" : ""));
        }
        return lines;
    }
}
