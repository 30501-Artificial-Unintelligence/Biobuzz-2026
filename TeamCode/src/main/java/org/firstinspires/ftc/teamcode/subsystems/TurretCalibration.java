package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public final class TurretCalibration {
    private TurretCalibration() {}
    // The existing shooter motor owns this port. Only read its raw controller count.
    public static final String ENCODER_MOTOR = "motor_one";
    public static final int ENCODER_PORT = 0;
    // ELC V2 quadrature. 48T servo to 24T intermediate is upstream of the encoder.
    // Only the 35T intermediate pinion to 57T ring enters degreesPerTick().
    public static volatile int COUNTS_PER_REV = 4000;
    public static volatile int PINION_TEETH = 35, RING_TEETH = 57;
    public static volatile int ENCODER_SIGN = 1, SERVO_SIGN = 1;
    // Provisional previous CW entry (-72.32 degrees) rescaled from 36T to 35T.
    // Recheck the first Right CW entry against a physical forward mark.
    public static volatile double HOME_CW_ENTRY_DEG = -70.31;
    public static volatile double HOME_POWER = 1.0;
    public static volatile double HOME_SLOW_POWER = .20;
    public static volatile boolean INVERT_HOME_SWITCH = false;

    // PID output per degree, degree-second and degree/second. Both kS values are magnitudes.
    public static volatile double kP = .005, kI = 0, kD = .00015;
    public static volatile double kS_LEFT = .145, kS_RIGHT = .135;
    public static volatile double MAX_POWER = .50, TOLERANCE_DEG = 2;

    public static double degreesPerTick() {
        int c = COUNTS_PER_REV, p = PINION_TEETH, r = RING_TEETH, sign = ENCODER_SIGN;
        if (c <= 0 || p <= 0 || r <= 0 || (sign != 1 && sign != -1)) return Double.NaN;
        return sign * 360.0 * p / (c * (double) r);
    }
}
