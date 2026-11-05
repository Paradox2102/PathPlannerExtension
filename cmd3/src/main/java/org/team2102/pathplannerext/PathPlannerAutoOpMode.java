package org.team2102.pathplannerext;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.OpMode;

/**
 * Base class for an autonomous opmode that runs one PathPlanner auto.
 * <p>
 * The auto command is built when the opmode is selected (while the robot is still disabled), so
 * there is no delay when the match starts. It is scheduled on enable and cancelled when auto ends.
 * <p>
 * To add an auto, annotate a class with {@code @Autonomous(name = "...")}, extend this class, and
 * pass your {@link PathPlannerAutoLoader} and the PathPlanner auto's file name:
 * <pre>{@code
 * @Autonomous(name = "Left Sweep")
 * public class LeftSweepAuto extends PathPlannerAutoOpMode {
 *     public LeftSweepAuto(Robot robot) {
 *         super(robot.getRobotContainer().getAutoLoader(), "LeftSweep");
 *     }
 * }
 * }</pre>
 * To change settings for one auto, also pass an {@link AutoConfig}:
 * <pre>{@code
 * super(loader, "PreciseShot", AutoConfig.defaults()
 *     .withPathOverride("ToSpeaker", f -> f.withPositionTolerance(0.02)));
 * }</pre>
 */
public abstract class PathPlannerAutoOpMode implements OpMode {
    private final Command m_autoCommand;

    /** Runs the auto with the robot's default settings ({@link AutoConfig#defaults()}). */
    protected PathPlannerAutoOpMode(PathPlannerAutoLoader loader, String autoName) {
        this(loader, autoName, AutoConfig.defaults());
    }

    /** Runs the auto with the given settings. */
    protected PathPlannerAutoOpMode(PathPlannerAutoLoader loader, String autoName, AutoConfig config) {
        m_autoCommand = loader.buildAuto(autoName, config);
    }

    @Override
    public void start() {
        Scheduler.getDefault().schedule(m_autoCommand);
    }

    @Override
    public void end() {
        Scheduler.getDefault().cancel(m_autoCommand);
    }
}
