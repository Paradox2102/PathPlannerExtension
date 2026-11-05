package org.team2102.pathplannerext;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * What a {@link HeadingOverride} is given each loop while the robot is inside its zone.
 * <p>
 * Everything is in field coordinates (blue-alliance origin, WPILib convention). On the red
 * alliance the path has already been flipped, so the pose and path heading are on the red side;
 * {@code flipped} says so, for overrides that aim at something drawn for blue.
 *
 * @param pose              the robot's estimated pose
 * @param fieldVelocity     the robot's measured field-relative velocity, m/s
 * @param progressFraction  how far along the path the robot is, 0 to 1
 * @param progressDistance  distance along the path to the robot's progress point, m
 * @param remainingDistance distance along the path still to go, m
 * @param pathHeading       the heading the path itself wants here (its planned holonomic
 *                          rotation, or the final rotation once the follower is in its end zone)
 * @param zoneName          the zone's name as written in the PathPlanner GUI, e.g. {@code Aim(2.5)}
 * @param zoneFraction      how far through the zone the robot is, 0 to 1
 * @param timeInZone        time since the robot entered the zone, s
 * @param flipped           true if the path was flipped for the red alliance
 */
public record HeadingContext(
        Pose2d pose,
        Translation2d fieldVelocity,
        double progressFraction,
        double progressDistance,
        double remainingDistance,
        Rotation2d pathHeading,
        String zoneName,
        double zoneFraction,
        double timeInZone,
        boolean flipped) {}
