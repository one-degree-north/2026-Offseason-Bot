package frc.libs.logging;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.util.function.FloatSupplier;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.LongSupplier;
import org.littletonrobotics.junction.Logger;

public class Notifier {
    private static final Map<Class<?>, BiConsumer<String, Object>> typeDispatchers = new HashMap<>();
    private static final String logFormat = "%s/%s";
    private static final String nullStr = "null";
    private static final String unsupportedLog = "Unsupported logger type: %s\n At %s value %s";
    private static final String errorKeyFormat = "%s/error";
    private static final String warningKeyFormat = "%s/warning";
    private static final String stackTraceFormat = "%s\n\n%s";
    private static Subsystem ctx;

    /**
     * sets the loggers context to the specified subsytem which will then be used in
     * subsequent logs
     * without having to re specify the subsystem
     *
     * @param mSubsystem the subsytem to set the context to
     */
    public static void setContext(Subsystem mSubsystem) {
        ctx = mSubsystem;
    }

    /**
     * clears the context requireing any subsequent logs to manually specificy
     * context
     */
    public static void clearContext() {
        ctx = null;
    }

    static {
        typeDispatchers.put(byte[].class, (key, val) -> Logger.recordOutput(key, (byte[]) val));
        typeDispatchers.put(byte[][].class, (key, val) -> Logger.recordOutput(key, (byte[][]) val));

        typeDispatchers.put(boolean.class, (key, val) -> Logger.recordOutput(key, (boolean) val));
        typeDispatchers.put(
                BooleanSupplier.class, (key, val) -> Logger.recordOutput(key, (BooleanSupplier) val));
        typeDispatchers.put(boolean[].class, (key, val) -> Logger.recordOutput(key, (boolean[]) val));
        typeDispatchers.put(
                boolean[][].class, (key, val) -> Logger.recordOutput(key, (boolean[][]) val));

        typeDispatchers.put(int.class, (key, val) -> Logger.recordOutput(key, (int) val));
        typeDispatchers.put(int[].class, (key, val) -> Logger.recordOutput(key, (int[]) val));
        typeDispatchers.put(int[][].class, (key, val) -> Logger.recordOutput(key, (int[][]) val));

        typeDispatchers.put(float.class, (key, val) -> Logger.recordOutput(key, (float) val));
        typeDispatchers.put(
                FloatSupplier.class,
                (key, val) -> Logger.recordOutput(key, ((FloatSupplier) val).getAsFloat()));
        typeDispatchers.put(float[].class, (key, val) -> Logger.recordOutput(key, (float[]) val));
        typeDispatchers.put(float[][].class, (key, val) -> Logger.recordOutput(key, (float[][]) val));

        typeDispatchers.put(long.class, (key, val) -> Logger.recordOutput(key, (long) val));
        typeDispatchers.put(
                LongSupplier.class, (key, val) -> Logger.recordOutput(key, (LongSupplier) val));
        typeDispatchers.put(long[].class, (key, val) -> Logger.recordOutput(key, (long[]) val));
        typeDispatchers.put(long[][].class, (key, val) -> Logger.recordOutput(key, (long[][]) val));

        typeDispatchers.put(double.class, (key, val) -> Logger.recordOutput(key, (double) val));
        typeDispatchers.put(
                DoubleSupplier.class, (key, val) -> Logger.recordOutput(key, (DoubleSupplier) val));
        typeDispatchers.put(double[].class, (key, val) -> Logger.recordOutput(key, (double[]) val));
        typeDispatchers.put(double[][].class, (key, val) -> Logger.recordOutput(key, (double[][]) val));

        typeDispatchers.put(String.class, (key, val) -> Logger.recordOutput(key, (String) val));
        typeDispatchers.put(String[].class, (key, val) -> Logger.recordOutput(key, (String[]) val));
        typeDispatchers.put(String[][].class, (key, val) -> Logger.recordOutput(key, (String[][]) val));

        typeDispatchers.put(
                Pose2d.class,
                (key, val) -> {
                    Logger.recordOutput(key, (Pose2d) val);
                });

        typeDispatchers.put(
                Pose3d.class,
                (key, val) -> {
                    Logger.recordOutput(key, (Pose3d) val);
                });
    }

    private static String formatStackTrace(StackTraceElement[] trace) {
        StringBuilder sb = new StringBuilder();
        for (StackTraceElement e : trace) {
            sb.append(e).append('\n');
        }
        return sb.toString();
    }

    /**
     * logs error messages to various output consoles
     *
     * @param error the error message
     */
    public static void error(String error) {
        String out = stackTraceFormat.formatted(error, formatStackTrace(Thread.currentThread().getStackTrace()));
        ConsoleLogger.consoleError(out);
        System.out.println(out);
    }

    /**
     * logs the exception to various consoles
     *
     * @param exception the exception to log
     */
    public static void error(Exception exception) {
        String out = stackTraceFormat.formatted(
                exception.getMessage(), formatStackTrace(exception.getStackTrace()));
        System.out.println(out);
        ConsoleLogger.consoleError(out);
    }

    /**
     * logs the exception to various consoles
     *
     * @param erroredSubsystem the subsytem in witch the error occured
     * @param error            the error message
     */
    public static void error(Subsystem erroredSubsystem, String error) {
        Notifier.error(error);
        Logger.recordOutput(
                errorKeyFormat.formatted(erroredSubsystem.getClass().getSimpleName()), error);
    }

    /**
     * outputs a warning to the driverstation
     *
     * @param warning the warning messgae
     */
    public static void warning(String warning) {
        ConsoleLogger.consoleWarning(warning);
    }

    /**
     * outputs a warning to the driverstation and the subsytems context
     *
     * @param warnedSubsytem the subsystem in which the warning occured
     * @param warning        the warning messgae
     */
    public static void warning(Subsystem warnedSubsytem, String warning) {
        ConsoleLogger.consoleWarning(warning);
        Logger.recordOutput(
                warningKeyFormat.formatted(warnedSubsytem.getClass().getSimpleName()), warning);
    }

    /**
     * @param msg the message to log
     */
    public static void message(String msg) {
        ConsoleLogger.consoleLog(msg);
        System.out.println(msg); // goes to advantagkit console
    }

    /**
     * @param mSubsystem the context for this log
     * @param key        the advantageKit key the output the log
     * @param value      the value to log
     */
    public static void log(Subsystem mSubsystem, String key, Object value) {

        setContext(mSubsystem);
        log(key, value);
        clearContext();
    }

    /**
     * @param key   the key to log to
     * @param value the value to log this must be of the same type as prior logs
     *              with the same key
     */
    public static void log(String key, Object value) {

        if (ctx != null) {
            key = logFormat.formatted(ctx.getName(), key);
        }

        if (value == null) {
            Logger.recordOutput(key, nullStr);
            return;
        }

        Class<?> clazz = value.getClass();

        if (clazz == Integer.class)
            clazz = int.class;
        else if (clazz == Boolean.class)
            clazz = boolean.class;
        else if (clazz == Float.class)
            clazz = float.class;
        else if (clazz == Long.class)
            clazz = long.class;
        else if (clazz == Double.class)
            clazz = double.class;

        final BiConsumer<String, Object> dispatcher = typeDispatchers.get(clazz);

        if (dispatcher != null) {
            dispatcher.accept(key, value);
        } else {
            Logger.recordOutput(key, value.toString());
            warning(unsupportedLog.formatted(clazz.getSimpleName(), key, value.toString()));
        }
    }

    public static <E extends Enum<E>> void log(Subsystem mSubsystem, String key, E value) {

        key = logFormat.formatted(mSubsystem.getName(), key);

        Logger.recordOutput(key, value);
    }

    public static <E extends Enum<E>> void log(Subsystem mSubsystem, String key, E[] value) {
        key = logFormat.formatted(mSubsystem.getName(), key);

        Logger.recordOutput(key, value);
    }

    public static <E extends Enum<E>> void log(Subsystem mSubsystem, String key, E[][] value) {
        key = logFormat.formatted(mSubsystem.getName(), key);

        Logger.recordOutput(key, value);
    }

    public static <E extends Enum<E>> void log(String key, E value) {

        if (ctx != null) {
            key = logFormat.formatted(ctx.getName(), key);
        }

        Logger.recordOutput(key, value);
    }

    public static <E extends Enum<E>> void log(String key, E[] value) {

        if (ctx != null) {
            key = logFormat.formatted(ctx.getName(), key);
        }

        Logger.recordOutput(key, value);
    }

    public static <E extends Enum<E>> void log(String key, E[][] value) {

        if (ctx != null) {
            key = logFormat.formatted(ctx.getName(), key);
        }

        Logger.recordOutput(key, value);
    }
}
