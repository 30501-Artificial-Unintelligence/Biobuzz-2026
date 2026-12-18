package org.firstinspires.ftc.teamcode.subsystems;

import android.content.Context;
import android.content.SharedPreferences;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Match code uses only the servo settings. The encoder helpers are for Abs Encoder Test. */
@Configurable
public final class TurretCalibration {
    public static final String ENCODER_NAME = "turretEncoder";
    // Encoder is on the 24T/36T shaft. Only servo commands use both gear stages.
    public static final double TURRET_PER_ENCODER = 36.0 / 57.0;
    public static final double TURRET_PER_SERVO = (48.0 / 24.0) * TURRET_PER_ENCODER;
    public static final double ENCODER_PERIOD_RAD = 2.0 * Math.PI * TURRET_PER_ENCODER;
    public static final double MAX_SAMPLE_GAP_S = 0.15;
    public static final double SERVO_TRAVEL_DEG = 270.0;
    public static final double TURRET_TRAVEL_RAD = Math.toRadians(SERVO_TRAVEL_DEG * TURRET_PER_SERVO);
    public static final double ENCODER_MIN_VOLTS = 0.100;
    public static final double ENCODER_MAX_VOLTS = 3.245;
    public static final double ENCODER_SPAN_VOLTS = ENCODER_MAX_VOLTS - ENCODER_MIN_VOLTS;

    // Match OpModes snapshot these Panels settings at Start.
    public static int SERVO_SIGN = 1;
    public static boolean REVERSE_SECOND_SERVO = false;
    public static double SERVO_CENTER = 0.5;

    // Live Panels offset in normalized servo units, applied after direction reversal.
    public static volatile double SERVO_PRELOAD = 0.010;

    // Encoder settings only affect the tuning OpMode.
    public static int ENCODER_SIGN = -1;
    // Negative selects the zero saved by Abs Encoder Test on this Control Hub.
    public static double CENTER_VOLTS_OVERRIDE = -1.0;

    private static boolean servoCenterLoaded;
    private static final String SERVO_CENTER_KEY = "servoCenterPosition";
    private static final String ZERO_KEY = "forwardVolts";
    private final SharedPreferences prefs;

    public TurretCalibration(HardwareMap hardwareMap) {
        prefs = hardwareMap.appContext.getSharedPreferences("turretCalibration", Context.MODE_PRIVATE);
        loadServoCenter(hardwareMap);
    }

    public static void loadServoCenter(HardwareMap hardwareMap) {
        if (servoCenterLoaded) return;
        SharedPreferences saved = hardwareMap.appContext.getSharedPreferences("turretCalibration", Context.MODE_PRIVATE);
        double center = saved.getFloat(SERVO_CENTER_KEY, (float) SERVO_CENTER);
        if (Double.isFinite(center) && center > 0.0 && center < 1.0) SERVO_CENTER = center;
        servoCenterLoaded = true;
    }

    public boolean saveServoCenter(double position) {
        if (!Double.isFinite(position) || position <= 0.0 || position >= 1.0) return false;
        if (!prefs.edit().putFloat(SERVO_CENTER_KEY, (float) position).commit()) return false;
        SERVO_CENTER = position;
        servoCenterLoaded = true;
        return true;
    }

    /** Atomically save the forward command and both measured activation windows. */
    public boolean saveHomeSweep(double forward, double upLow, double upHigh,
            double downLow, double downHigh, boolean inverted, double step) {
        if (!(forward > 0 && forward < 1) || !validBand(upLow, upHigh)
                || !validBand(downLow, downHigh)
                || !(step > 0 && step <= 0.02)) return false;
        boolean saved = prefs.edit()
                .putFloat(SERVO_CENTER_KEY, (float) forward)
                .putFloat("homeForward", (float) forward)
                .putFloat("homeUpLow", (float) upLow).putFloat("homeUpHigh", (float) upHigh)
                .putFloat("homeDownLow", (float) downLow).putFloat("homeDownHigh", (float) downHigh)
                .putBoolean("reedInverted", inverted)
                .putFloat("homeStep", (float) step)
                .putFloat("homeServoSign", SERVO_SIGN)
                .putFloat("homeServoTravel", (float) SERVO_TRAVEL_DEG)
                .putFloat("homeRatio", (float) TURRET_PER_SERVO)
                .commit();
        if (saved) {
            SERVO_CENTER = forward;
            servoCenterLoaded = true;
        }
        return saved;
    }

    /** Forward, increasing low/high, decreasing low/high. Null until a valid save. */
    public double[] savedHomeSweep() {
        // A legacy analog sweep or different gearing cannot establish this reference.
        if (!prefs.contains("reedInverted") || prefs.getFloat("homeServoSign", 0) != SERVO_SIGN
                || prefs.getFloat("homeServoTravel", 0) != (float) SERVO_TRAVEL_DEG
                || prefs.getFloat("homeRatio", 0) != (float) TURRET_PER_SERVO) return null;
        double[] result = {prefs.getFloat("homeForward", -1),
                prefs.getFloat("homeUpLow", -1), prefs.getFloat("homeUpHigh", -1),
                prefs.getFloat("homeDownLow", -1), prefs.getFloat("homeDownHigh", -1)};
        return result[0] > 0 && result[0] < 1 && validBand(result[1], result[2])
                && validBand(result[3], result[4]) ? result : null;
    }

    /** Preserve the switch-to-forward angle even if the servo has turned while off. */
    public double forwardFromSweep(double midpoint, boolean inverted) {
        double[] saved = savedHomeSweep();
        if (saved == null || prefs.getBoolean("reedInverted", false) != inverted) return Double.NaN;
        double oldMidpoint = (saved[1] + saved[2] + saved[3] + saved[4]) / 4.0;
        double estimate = midpoint + (saved[0] - oldMidpoint);
        // Equivalent turret directions differ by a full turret revolution, not
        // a full servo revolution. Return an out-of-range value if none fits.
        double period = 2 * Math.PI / TURRET_TRAVEL_RAD;
        return estimate + period * Math.rint((0.5 - estimate) / period);
    }

    private static boolean validBand(double low, double high) {
        return low >= 0 && high <= 1 && low < high;
    }

    public double centerVolts() {
        return CENTER_VOLTS_OVERRIDE < 0
                ? prefs.getFloat(ZERO_KEY, -1.0f) : CENTER_VOLTS_OVERRIDE;
    }

    public static boolean validVoltage(double volts) {
        return volts >= ENCODER_MIN_VOLTS - 0.02 && volts <= ENCODER_MAX_VOLTS + 0.02;
    }

    public void saveForward(double volts) {
        if (!validVoltage(volts)) return;
        prefs.edit().putFloat(ZERO_KEY, (float) volts).apply();
        CENTER_VOLTS_OVERRIDE = -1.0;
    }

    /** Principal reading only. One encoder rotation spans about 227.37 turret degrees. */
    public static double angleRadians(double volts, double centerVolts, int sign) {
        if (!validVoltage(volts) || !validVoltage(centerVolts) || Math.abs(sign) != 1) {
            return Double.NaN;
        }
        double turns = (volts - centerVolts) / ENCODER_SPAN_VOLTS;
        return (turns - Math.floor(turns + 0.5)) * sign * ENCODER_PERIOD_RAD;
    }

    private static double travelMidpoint() {
        return SERVO_SIGN * (0.5 - SERVO_CENTER) * TURRET_TRAVEL_RAD;
    }

    /** At startup, check ambiguous() before accepting the first sample. */
    public static double unwrap(double principal, double previous) {
        if (!Double.isFinite(previous)) previous = travelMidpoint();
        return principal + ENCODER_PERIOD_RAD * Math.rint((previous - principal) / ENCODER_PERIOD_RAD);
    }

    public static boolean ambiguous(double principal) {
        // A second turn can fit inside servo travel. Allow two degrees of sensor error.
        double offset = unwrap(principal, Double.NaN) - travelMidpoint();
        return Math.abs(offset) >= ENCODER_PERIOD_RAD - TURRET_TRAVEL_RAD / 2.0 - Math.toRadians(2.0);
    }
}
