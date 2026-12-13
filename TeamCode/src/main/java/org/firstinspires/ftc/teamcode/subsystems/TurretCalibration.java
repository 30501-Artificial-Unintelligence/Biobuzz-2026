package org.firstinspires.ftc.teamcode.subsystems;

import android.content.Context;
import android.content.SharedPreferences;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Shared by the passive encoder test and match TeleOp. Positive angles are CCW. */
@Configurable
public final class TurretCalibration {
    public static final String ENCODER_NAME = "turretEncoder";
    public static final double TURRET_PER_SERVO = (48.0 / 24.0) * (36.0 / 57.0);
    public static final double SERVO_TRAVEL_DEG = 270.0;
    public static final double ENCODER_FULL_SCALE_VOLTS = 3.3;
    // A direct turret encoder measures the output angle without the servo gearing.
    public static final double TURRET_PER_ENCODER = 1.0;

    // Panels settings. Match TeleOp snapshots them at Start.
    public static int ENCODER_SIGN = 1;
    public static int SERVO_SIGN = 1;
    public static boolean REVERSE_SECOND_SERVO = false;
    public static double SERVO_CENTER = 0.5;
    // Negative selects the zero saved by Abs Encoder Test on this Control Hub.
    public static double CENTER_VOLTS_OVERRIDE = -1.0;

    private static final String ZERO_KEY = "forwardVolts";
    private final SharedPreferences prefs;

    public TurretCalibration(HardwareMap hardwareMap) {
        prefs = hardwareMap.appContext.getSharedPreferences("turretCalibration", Context.MODE_PRIVATE);
    }

    public double centerVolts() {
        return CENTER_VOLTS_OVERRIDE < 0
                ? prefs.getFloat(ZERO_KEY, -1.0f) : CENTER_VOLTS_OVERRIDE;
    }

    public static boolean validVoltage(double volts) {
        return volts >= 0 && volts <= ENCODER_FULL_SCALE_VOLTS;
    }

    public void saveForward(double volts) {
        if (!validVoltage(volts)) return;
        prefs.edit().putFloat(ZERO_KEY, (float) volts).apply();
        CENTER_VOLTS_OVERRIDE = -1.0;
    }

    public static double angleRadians(double volts, double centerVolts, int sign) {
        if (!validVoltage(volts) || !validVoltage(centerVolts) || Math.abs(sign) != 1) {
            return Double.NaN;
        }
        double turns = (volts - centerVolts) / ENCODER_FULL_SCALE_VOLTS;
        return (turns - Math.floor(turns + 0.5)) * 2.0 * Math.PI * sign * TURRET_PER_ENCODER;
    }
}
