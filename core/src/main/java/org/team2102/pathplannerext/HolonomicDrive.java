package org.team2102.pathplannerext;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * What the path follower needs from a holonomic (swerve) drivetrain. Implement it for your
 * drivetrain. You can see an example of this in the sample for CTRE's generated
 * swerve code PathPlanner2027Test.
 * <p>
 * It doesn't depend on a command framework: the path-following commands (command2 or command3)
 * are given the drivetrain's subsystem or mechanism separately, as their requirement.
 * <p>
 * Poses are field-relative, blue-alliance origin (WPILib convention).
 */
public interface HolonomicDrive {
    /** The robot's current estimated pose. */
    Pose2d getPose();

    /** The robot's current measured velocity, robot-relative. */
    ChassisVelocities getRobotVelocity();

    /** Drives at the given robot-relative velocity until told otherwise. */
    void driveRobotRelative(ChassisVelocities velocity);

    /** Resets the pose estimate to the given pose. */
    void resetPose(Pose2d pose);

    /**
     * Adds a vision pose measurement to the pose estimator. Only used by the simulation test tools
     * (see {@link org.team2102.pathplannerext.sim.BumpSimulation}); a drivetrain without vision
     * fusion can leave the default.
     *
     * @param pose             the measured robot pose
     * @param timestampSeconds when it was measured, in the {@link #currentTimeSeconds()} timebase
     * @param stdDevs          standard deviations [x m, y m, theta rad]
     */
    default void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
        throw new UnsupportedOperationException("This drivetrain does not accept vision measurements");
    }

    /** The current time in the timebase that {@link #addVisionMeasurement} timestamps use, s. */
    double currentTimeSeconds();
}
