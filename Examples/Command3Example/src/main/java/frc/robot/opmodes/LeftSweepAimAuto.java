package frc.robot.opmodes;

import com.pathplanner.lib.util.FlippingUtil;

import frc.robot.Robot;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.opmode.Autonomous;
import org.team2102.pathplannerext.HeadingContext;
import org.team2102.pathplannerext.HeadingOverrides;
import org.team2102.pathplannerext.PathPlannerAutoOpMode;

/**
 * Runs the PathPlanner auto "LeftSweepAim": while the robot is inside the path's "AirHub" zone, a
 * heading override keeps it facing the hub as it drives.
 */
@Autonomous(name = "Left Sweep Aim")
public class LeftSweepAimAuto extends PathPlannerAutoOpMode {
    /** The hub's position on the blue side of the field, m. */
    private static final Translation2d kBlueHub = new Translation2d(4.62, 4.03);

    public LeftSweepAimAuto(Robot robot) {
        super(robot.getRobotContainer().getAutoLoader(), "LeftSweepAim");
        HeadingOverrides.register("AirHub", LeftSweepAimAuto::aimAtHub);
    }

    /** The heading that points the robot at the hub, from wherever it is now. */
    private static Rotation2d aimAtHub(HeadingContext context) {
        // Field points are written for the blue alliance. When the path is flipped for red, the
        // robot is on the red side, so flip the target the same way PathPlannerLib flips the path.
        Translation2d hub = context.flipped() ? FlippingUtil.flipFieldPosition(kBlueHub) : kBlueHub;
        Translation2d toHub = hub.minus(context.pose().getTranslation());
        return Rotation2d.fromRadians(Math.atan2(toHub.getY(), toHub.getX()));
    }
}
