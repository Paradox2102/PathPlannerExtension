package org.team2102.pathplannerext;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.OpMode;

/**
 * Base class for an autonomous opmode that runs one PathPlanner auto (command2 version), for
 * robots using OpModeRobot. (With TimedRobot, use {@link PositionAutoBuilder#buildAuto(String)} or
 * {@code AutoBuilder.buildAutoChooser()} the usual PathPlanner way instead.)
 * <p>
 * The auto command is built when the opmode is selected (while the robot is still disabled), so
 * there is no delay when the match starts. It is scheduled on enable and cancelled when auto ends.
 * {@link PositionAutoBuilder#configure} must have been called first.
 * <pre>{@code
 * @Autonomous(name = "Left Sweep")
 * public class LeftSweepAuto extends PathPlannerAutoOpMode {
 *     public LeftSweepAuto(Robot robot) {
 *         super("LeftSweep");
 *     }
 * }
 * }</pre>
 * To change settings for one auto, also pass an {@link AutoConfig}:
 * <pre>{@code
 * super("PreciseShot", AutoConfig.defaults()
 *     .withPathOverride("ToSpeaker", f -> f.withPositionTolerance(0.02)));
 * }</pre>
 */
public abstract class PathPlannerAutoOpMode implements OpMode {
    private final Command m_autoCommand;

    /** Runs the auto with the robot's default settings ({@link AutoConfig#defaults()}). */
    protected PathPlannerAutoOpMode(String autoName) {
        this(autoName, AutoConfig.defaults());
    }

    /** Runs the auto with the given settings. */
    protected PathPlannerAutoOpMode(String autoName, AutoConfig config) {
        m_autoCommand = PositionAutoBuilder.buildAuto(autoName, config);
    }

    @Override
    public void start() {
        CommandScheduler.getInstance().schedule(m_autoCommand);
    }

    @Override
    public void end() {
        CommandScheduler.getInstance().cancel(m_autoCommand);
    }
}
