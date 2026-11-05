package org.team2102.pathplannerext;

import java.util.function.Supplier;

import org.wpilib.command3.Command;

/**
 * An event marker on a path, from the PathPlanner GUI. Its command starts when the robot's
 * progress along the path reaches {@code position}. A zone marker (with an {@code endPosition})
 * cancels its command when progress reaches the end position; a point marker's command runs until
 * it finishes. Either way it is cancelled if the path command ends first.
 * <p>
 * Positions are waypoint-relative, as in the GUI: 1.5 is halfway between waypoints 1 and 2.
 *
 * @param name         the marker's name (shown in the GUI and the log)
 * @param position     where the command starts, waypoint-relative
 * @param endPosition  where a zone's command is cancelled, waypoint-relative; NaN for a point marker
 * @param command      creates the marker's command, or null if the marker has no command
 */
public record PathEvent(String name, double position, double endPosition, Supplier<Command> command) {
    /** True for a zone marker (one with an end position). */
    public boolean isZone() {
        return !Double.isNaN(endPosition);
    }
}
