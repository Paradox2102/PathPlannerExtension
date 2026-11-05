package org.team2102.pathplannerext;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.Locale;

import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;

import org.team2102.pathplannerext.sim.BlockSimulation;
import org.team2102.pathplannerext.sim.BumpSimulation;

/**
 * Writes one CSV file per path run, with one row per loop, for analysis in a spreadsheet.
 * <p>
 * Files are named {@code Follow_<path>_<date>_<time>.csv} and written to:
 * <ul>
 *   <li>simulation: the {@code logs} folder in the project directory;</li>
 *   <li>robot: {@code /u/logs} on a USB drive if one is plugged in, otherwise the {@code logs}
 *       folder in {@code Filesystem.getOperatingDirectory()} (on a SystemCore, the folder the
 *       robot program runs from).</li>
 * </ul>
 * Next to each CSV, a text file with the same name ({@code .txt}) records how the run was set up:
 * path, alliance, sim or robot, the path's limits, the robot config, the follower settings, the
 * event markers and the heading override zones.
 * <p>
 * Columns (distances in meters, angles in degrees, speeds in m/s, angular speeds in rad/s,
 * velocities field-relative):
 * <ul>
 *   <li><b>target_*</b>: the trajectory at the robot's progress point (what our follower aims for);
 *       target_rot_deg is the heading actually tracked, which is a heading override's (blended)
 *       heading while one is active;</li>
 *   <li><b>ideal_*</b>: the trajectory at the elapsed time (where a time-based follower such as
 *       stock PathPlanner would want the robot to be now);</li>
 *   <li><b>actual_*</b>: the robot's measured pose and velocity;</li>
 *   <li><b>cmd_*</b>: the velocity command sent to the drivetrain;</li>
 *   <li><b>true_*</b>: where the robot really is during a {@link BumpSimulation} bump (otherwise
 *       the same as actual_*);</li>
 *   <li><b>blocked</b>: 1 while a {@link BlockSimulation} block holds the robot still;</li>
 *   <li><b>stalled</b>: 1 while the follower thinks progress has stalled (speed capped at stallSpeed);</li>
 *   <li><b>finish_reason</b>: on the last row, why the path ended (TOLERANCE, SETTLE_TIMEOUT or
 *       PATH_TIMEOUT);</li>
 *   <li><b>path_rot_deg</b>: the path's own heading at the progress point (before any override);</li>
 *   <li><b>heading_override</b>: the name of the zone overriding the heading, empty when none
 *       (see {@link HeadingOverrides}).</li>
 * </ul>
 */
public class PathLogger {
    /** Set to false to turn path logging off. */
    public static final boolean kEnabled = true;

    private static final String kHeader = String.join(",",
        "time", "progress", "progress_time",
        "target_x", "target_y", "target_rot_deg", "target_speed", "target_vx", "target_vy", "target_omega",
        "ideal_x", "ideal_y", "ideal_rot_deg", "ideal_speed",
        "actual_x", "actual_y", "actual_rot_deg", "actual_speed", "actual_vx", "actual_vy", "actual_omega",
        "cmd_vx", "cmd_vy", "cmd_omega",
        "cross_track_error", "ideal_distance_error", "rotation_error_deg", "end_zone",
        "true_x", "true_y", "blocked", "stalled", "finish_reason",
        "path_rot_deg", "heading_override");

    private static final DateTimeFormatter kFileTime = DateTimeFormatter.ofPattern("yyyy-MM-dd_HH-mm-ss");

    private final Timer m_timer = new Timer();
    private BufferedWriter m_writer;

    /**
     * Opens a new log file for a run of the given path. Closes any file already open.
     *
     * @param pathName the path's name (used in the file name)
     * @param info     lines describing the run (settings etc.), written to a text file with the
     *                 same name as the CSV ({@code Follow_<path>_<date>_<time>.txt})
     */
    public void open(String pathName, String... info) {
        close();
        if (!kEnabled) {
            return;
        }
        String safeName = pathName.replaceAll("[^A-Za-z0-9_-]", "_");
        String baseName = "Follow_" + safeName + "_" + LocalDateTime.now().format(kFileTime);
        File directory = logDirectory();

        if (info.length > 0) {
            File infoFile = new File(directory, baseName + ".txt");
            try (BufferedWriter infoWriter = new BufferedWriter(new FileWriter(infoFile))) {
                for (String line : info) {
                    infoWriter.write(line);
                    infoWriter.newLine();
                }
            } catch (IOException ex) {
                DriverStationErrors.reportWarning("PathLogger: could not write " + infoFile + ": " + ex.getMessage(), false);
            }
        }

        File file = new File(directory, baseName + ".csv");
        try {
            m_writer = new BufferedWriter(new FileWriter(file));
            m_writer.write(kHeader);
            m_writer.newLine();
        } catch (IOException ex) {
            DriverStationErrors.reportWarning("PathLogger: could not open " + file + ": " + ex.getMessage(), false);
            m_writer = null;
        }
        m_timer.reset();
        m_timer.start();
    }

    /**
     * Writes one row. Call once per loop, after the follower has calculated its command.
     *
     * @param follower         the follower (provides the target and errors)
     * @param trajectory       the trajectory being followed (provides the time-based ideal)
     * @param actualPose       the robot's measured pose
     * @param actualVelocity   the robot's measured field-relative velocity
     * @param commandVelocity  the field-relative velocity command from the follower
     * @param headingOverride  the name of the zone overriding the heading this loop, or ""
     */
    public void log(
            PositionPathFollower follower,
            PathPlannerTrajectory trajectory,
            Pose2d actualPose,
            ChassisVelocities actualVelocity,
            ChassisVelocities commandVelocity,
            String headingOverride) {
        if (m_writer == null) {
            return;
        }
        double time = m_timer.get();
        Pose2d targetPose = follower.getTargetPose();
        PathPlannerTrajectoryState targetState = follower.getTargetState();
        PathPlannerTrajectoryState idealState = trajectory.sample(time);

        double rotationError = targetPose.getRotation().minus(actualPose.getRotation()).getDegrees();
        double idealDistanceError = idealState.pose.getTranslation().getDistance(actualPose.getTranslation());

        StringBuilder row = new StringBuilder(400);
        append(row, time);
        append(row, follower.getProgressFraction());
        append(row, follower.getProgressTime());

        append(row, targetPose.getX());
        append(row, targetPose.getY());
        append(row, targetPose.getRotation().getDegrees());
        append(row, targetState.linearVelocity);
        append(row, targetState.fieldSpeeds.vx);
        append(row, targetState.fieldSpeeds.vy);
        append(row, targetState.fieldSpeeds.omega);

        append(row, idealState.pose.getX());
        append(row, idealState.pose.getY());
        append(row, idealState.pose.getRotation().getDegrees());
        append(row, idealState.linearVelocity);

        append(row, actualPose.getX());
        append(row, actualPose.getY());
        append(row, actualPose.getRotation().getDegrees());
        append(row, Math.hypot(actualVelocity.vx, actualVelocity.vy));
        append(row, actualVelocity.vx);
        append(row, actualVelocity.vy);
        append(row, actualVelocity.omega);

        append(row, commandVelocity.vx);
        append(row, commandVelocity.vy);
        append(row, commandVelocity.omega);

        append(row, follower.getCrossTrackError());
        append(row, idealDistanceError);
        append(row, rotationError);
        row.append(follower.isInEndZone() ? 1 : 0).append(',');

        // Where the robot really is: differs from actual_* only while a simulated bump is being corrected.
        Pose2d truePose = BumpSimulation.truePoseOr(actualPose);
        append(row, truePose.getX());
        append(row, truePose.getY());
        row.append(BlockSimulation.isBlocked() ? 1 : 0).append(',');
        row.append(follower.isStalled() ? 1 : 0).append(',');
        // Empty until the path ends; the last row says why it ended.
        if (follower.isFinished()) {
            row.append(follower.getFinishReason());
        }
        row.append(',');
        // The path's own heading (target_rot_deg is the heading actually tracked, which differs
        // while a heading override is active or being blended out), and the overriding zone.
        append(row, follower.getPathHeading().getDegrees());
        // Quoted, since zone names with arguments contain commas, e.g. "Face(90, 2)".
        row.append('"').append(headingOverride.replace("\"", "\"\"")).append('"');

        try {
            m_writer.write(row.toString());
            m_writer.newLine();
        } catch (IOException ex) {
            DriverStationErrors.reportWarning("PathLogger: write failed: " + ex.getMessage(), false);
            close();
        }
    }

    /** Flushes and closes the current file. Safe to call more than once. */
    public void close() {
        m_timer.stop();
        if (m_writer == null) {
            return;
        }
        try {
            m_writer.close();
        } catch (IOException ex) {
            DriverStationErrors.reportWarning("PathLogger: close failed: " + ex.getMessage(), false);
        }
        m_writer = null;
    }

    private static void append(StringBuilder row, double value) {
        row.append(String.format(Locale.ROOT, "%.5f", value)).append(',');
    }

    /** Same locations WPILib's DataLogManager uses. */
    private static File logDirectory() {
        File directory;
        if (RobotBase.isReal()) {
            File usb = new File("/u");
            directory = usb.isDirectory() && usb.canWrite() ? new File("/u/logs") : new File(Filesystem.getOperatingDirectory(), "logs");
        } else {
            directory = new File(Filesystem.getOperatingDirectory(), "logs");
        }
        if (!directory.isDirectory() && !directory.mkdirs()) {
            DriverStationErrors.reportWarning("PathLogger: could not create " + directory, false);
        }
        return directory;
    }
}
