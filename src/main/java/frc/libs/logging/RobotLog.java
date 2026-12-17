package frc.libs.logging;

import java.util.HashMap;
import java.util.Map;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.util.struct.Struct;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public final class RobotLog {
    private static final Map<String, StructPublisher<?>> structPublishers = new HashMap<>();

    private RobotLog() {
    }

    public static void log(String key, double data) {
        SmartDashboard.putNumber(key, data);
    }

    public static void log(String key, boolean data) {
        SmartDashboard.putBoolean(key, data);
    }

    public static void log(String key, String data) {
        SmartDashboard.putString(key, data);
    }

    @SuppressWarnings("unchecked")
    public static <T> void log(String name, T data, Struct<T> struct) {
        String topicName = "SmartDashboard/" + name;
        StructPublisher<T> publisher = (StructPublisher<T>) structPublishers.computeIfAbsent(
                topicName,
                k -> NetworkTableInstance.getDefault().getStructTopic(k, struct).publish());
        publisher.set(data);
    }

    public static void warn(String warning) {
        DriverStation.reportWarning(warning, false);
    }

    public static void error(String error) {
        DriverStation.reportError(error, false);
    }
}
