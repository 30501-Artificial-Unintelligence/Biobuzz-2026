package org.firstinspires.ftc.teamcode.subsystems;

import android.content.Context;
import android.content.SharedPreferences;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Configurable
public final class TurretCalibration {
    public static final String ENCODER_NAME = "turretEncoder";
    // 60T servo -> 48T encoder shaft, then 36T -> 57T turret.
    public static final double TURRET_PER_ENCODER = 36.0 / 57.0;
    public static final double TURRET_PER_SERVO = (60.0 / 48.0) * TURRET_PER_ENCODER;
    public static final double ENCODER_PERIOD_DEG = 360.0 * TURRET_PER_ENCODER;
    // Provisional endpoints from a hand sweep. Use the full span for wraparound.
    public static final double ENCODER_MIN_VOLTS = 0.010;
    public static final double ENCODER_MAX_VOLTS = 3.256;
    public static final double ENCODER_SPAN_VOLTS = ENCODER_MAX_VOLTS - ENCODER_MIN_VOLTS;

    // Positive turret angle is left (CCW viewed from above).
    public static volatile int ENCODER_SIGN = -1;
    public static volatile int SERVO_SIGN = 1;
    // Measured CCW inactive -> active edge. The two-pass mean (-72.41) is not this edge.
    public static volatile double HOME_CCW_ENTRY_DEG = -72.50;
    public static volatile double HOME_POWER = 0.12;
    public static volatile boolean INVERT_HOME_SWITCH = false;
    // Power per degree, per degree-second, and per degree/second.
    public static volatile double kP = 0.012;
    public static volatile double kI = 0.0;
    public static volatile double kD = 0.0;
    public static volatile double kS_LEFT = 0.0;
    public static volatile double kS_RIGHT = 0.0;
    public static volatile double MAX_POWER = 0.25;
    public static volatile double TOLERANCE_DEG = 1.0;

    // A new shaft installation must never reuse the position-servo encoder zero.
    private static final String ZERO_KEY = "crForwardVolts";
    private final SharedPreferences prefs;

    public TurretCalibration(HardwareMap map) {
        prefs = map.appContext.getSharedPreferences("turretCalibration", Context.MODE_PRIVATE);
    }

    public double centerVolts() { return prefs.getFloat(ZERO_KEY, -1.0f); }

    public static boolean validVoltage(double volts) {
        // Leave headroom for samples closer to the wrap than the measured extrema.
        // Keep rail readings invalid even when the measured minimum is below 20 mV.
        return volts > 0.0 && volts < 3.3;
    }

    public boolean saveForward(double volts) {
        if (!validVoltage(volts)) return false;
        prefs.edit().putFloat(ZERO_KEY, (float) volts).apply();
        return true;
    }

    public static double unwrapDegrees(double volts, double zero, int sign, double previous) {
        if (!validVoltage(volts) || !validVoltage(zero) || (sign != 1 && sign != -1)) {
            return Double.NaN;
        }
        double raw = sign * (volts - zero) * ENCODER_PERIOD_DEG / ENCODER_SPAN_VOLTS;
        return raw + ENCODER_PERIOD_DEG * Math.rint((previous - raw) / ENCODER_PERIOD_DEG);
    }
}
