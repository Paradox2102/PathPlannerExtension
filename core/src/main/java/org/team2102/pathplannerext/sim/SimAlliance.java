package org.team2102.pathplannerext.sim;

import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;

/**
 * Simulation only: lets you choose the alliance when running without the real Driver Station
 * (the 2027 sim GUI has no way to set it).
 * <p>
 * Creates "Sim/Blue Alliance" in NetworkTables; check or uncheck it (e.g. in the sim GUI's
 * NetworkTables view) to switch between Blue 1 and Red 1. The alliance is only set at startup and
 * when that value changes, so a connected real Driver Station's setting still wins. Does nothing
 * on a real robot.
 * <pre>{@code
 * private final SimAlliance m_simAlliance = new SimAlliance(true); // start on blue
 *
 * @Override
 * public void simulationPeriodic() {
 *     m_simAlliance.update();
 * }
 * }</pre>
 */
public class SimAlliance {
    private final BooleanEntry m_blueAlliance;
    private Boolean m_lastBlue;

    /** @param blueByDefault true to start on Blue 1, false for Red 1 */
    public SimAlliance(boolean blueByDefault) {
        if (RobotBase.isSimulation()) {
            m_blueAlliance = NetworkTableInstance.getDefault()
                .getBooleanTopic("Sim/Blue Alliance").getEntry(blueByDefault);
            m_blueAlliance.set(blueByDefault);
        } else {
            m_blueAlliance = null;
        }
    }

    /** Applies the chosen alliance if it changed. Call from simulationPeriodic(). */
    public void update() {
        if (m_blueAlliance == null) {
            return;
        }
        boolean blue = m_blueAlliance.get();
        if (m_lastBlue == null || blue != m_lastBlue) {
            DriverStationSim.setAllianceStationId(blue ? AllianceStationID.BLUE_1 : AllianceStationID.RED_1);
            DriverStationSim.notifyNewData();
            m_lastBlue = blue;
        }
    }
}
