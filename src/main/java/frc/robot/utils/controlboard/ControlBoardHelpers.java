package frc.robot.utils.controlboard;

import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;

/**
 * NetworkTables interface for Team 2064's custom operator Control Board.
 */
public final class ControlBoardHelpers {
    private static final NetworkTableInstance ntInstance = NetworkTableInstance.getDefault();

    private ControlBoardHelpers() {}

    private static NetworkTableEntry getEntry(String key) {
        return ntInstance.getEntry(key);
    }

    public static void updateRobotStatus() {
        getEntry("/ControlBoard/Robot/GameTime").setDouble(DriverStation.getMatchTime());
        getEntry("/ControlBoard/Robot/Reef/Location").setString(getReefLocation());
        getEntry("/ControlBoard/Robot/Reef/Level").setNumber(getLevel());
        getEntry("/ControlBoard/Robot/Feeder").setString(getFeeder());
        getEntry("/ControlBoard/Robot/Barge/Cage").setString(getCage());
        getEntry("/ControlBoard/Robot/ScoreLocation").setString(getScoreLocation());
        getEntry("/ControlBoard/Robot/SelectedAuto").setString(getAuto());
    }

    public static void setAutos(String[] autos) {
        getEntry("/ControlBoard/Robot/Autos").setStringArray(autos);
    }

    public static int getLevel() {
        return (int) getEntry("/ControlBoard/Reef/Level").getDouble(0);
    }

    public static void setLevel(int value) {
        getEntry("/ControlBoard/Reef/Level").setDouble(value);
    }

    public static String getAuto() {
        return getEntry("/ControlBoard/SelectedAuto").getString("");
    }

    public static void setAuto(String value) {
        getEntry("/ControlBoard/SelectedAuto").setString(value);
    }

    public static String getCage() {
        return getEntry("/ControlBoard/Barge/Cage").getString("");
    }

    public static void setCage(String value) {
        getEntry("/ControlBoard/Barge/Cage").setString(value);
    }

    public static String getFeeder() {
        return getEntry("/ControlBoard/Feeder").getString("");
    }

    public static void setFeeder(String value) {
        getEntry("/ControlBoard/Feeder").setString(value);
    }

    public static String getScoreLocation() {
        return getEntry("/ControlBoard/ScoreLocation").getString("");
    }

    public static void setScoreLocation(String value) {
        getEntry("/ControlBoard/ScoreLocation").setString(value);
    }

    public static String getReefLocation() {
        return getEntry("/ControlBoard/Reef/Location").getString("");
    }

    public static void setReefLocation(String value) {
        getEntry("/ControlBoard/Reef/Location").setString(value);
    }

    public static void setHasCoral(boolean value) {
        getEntry("/ControlBoard/Robot/HasCoral").setBoolean(value);
    }

    public static void setClamped(boolean value) {
        getEntry("/ControlBoard/Robot/Clamped").setBoolean(value);
    }
}
