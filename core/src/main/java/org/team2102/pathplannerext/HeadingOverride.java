package org.team2102.pathplannerext;

import org.wpilib.math.geometry.Rotation2d;

/**
 * Takes over the robot's heading while it is inside a zone on a path. Register one by zone name
 * with {@link HeadingOverrides}; any event-marker zone with that name, in any path, then uses it.
 * <p>
 * Called once per loop while the robot is inside the zone. It only chooses the heading: the
 * translation still follows the path. The follower takes care of the rest:
 * <ul>
 *   <li>a moving target (the returned heading changing from loop to loop) gets a matching turn-rate
 *       feedforward, so the robot keeps up with it instead of lagging behind;</li>
 *   <li>entering and leaving the zone are smoothed: the heading target moves to the new heading no
 *       faster than the path's max angular velocity and acceleration (from the GUI), so the robot
 *       doesn't snap around;</li>
 *   <li>if the zone reaches the end of the path, the path only finishes once the robot is within
 *       rotationTolerance of the override's heading.</li>
 * </ul>
 * Keep it quick (it runs in the robot loop) and don't throw: if it throws, the error is reported
 * and the zone falls back to the path's heading for the rest of that run.
 */
@FunctionalInterface
public interface HeadingOverride {
    /**
     * @param context where the robot is and where it is along the path and zone
     * @return the target heading (field-relative), or null to use the path's own heading this loop
     */
    Rotation2d targetHeading(HeadingContext context);
}
