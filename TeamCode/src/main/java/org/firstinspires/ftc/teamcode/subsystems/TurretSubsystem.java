package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/** Open-loop dual SWYFT turret. All reported values are commands, not measurements. */
public final class TurretSubsystem {
    public enum State { DISABLED, TRACKING, BOUNDARY_HOLD }

    private static final double RADIANS_PER_POSITION = Math.toRadians(
            TurretCalibration.SERVO_TRAVEL_DEG * TurretCalibration.TURRET_PER_SERVO);
    private static final double LIMIT = Math.toRadians(170.0);
    private static final double HYSTERESIS = Math.toRadians(3.0);

    private final ServoImplEx servo;
    private final ServoImplEx servo2;
    private final boolean reverseSecondServo = TurretCalibration.REVERSE_SECOND_SERVO;
    private final int sign = TurretCalibration.SERVO_SIGN;
    private final double center = TurretCalibration.SERVO_CENTER;
    private final double minAngle;
    private final double maxAngle;
    private State state = State.DISABLED;
    private double target = Double.NaN;
    private double position = Double.NaN;

    public TurretSubsystem(HardwareMap hardwareMap) {
        if (!(center > 0 && center < 1) || (sign != 1 && sign != -1)) {
            throw new IllegalArgumentException("Check SERVO_CENTER (0..1) and SERVO_SIGN (+1 or -1)");
        }
        // A center trim reduces travel on one side. Respect both PWM endpoints.
        double atZero = -sign * center * RADIANS_PER_POSITION;
        double atOne = sign * (1.0 - center) * RADIANS_PER_POSITION;
        minAngle = Math.max(-LIMIT, Math.min(atZero, atOne));
        maxAngle = Math.min(LIMIT, Math.max(atZero, atOne));

        servo = hardwareMap.get(ServoImplEx.class, "turretServo");
        servo2 = hardwareMap.get(ServoImplEx.class, "turretServo2");
        PwmControl.PwmRange range = new PwmControl.PwmRange(500, 2500);
        servo.setPwmRange(range);
        servo2.setPwmRange(range);
    }

    /** Immediately command the robot-relative angle, positive CCW from forward. */
    public void setTargetAngleRadians(double radians) {
        if (!Double.isFinite(radians)) {
            stop();
            return;
        }
        double requested = Math.atan2(Math.sin(radians), Math.cos(radians));
        // Keep the same end stop through +/-180 noise. Require re-entry by
        // three degrees before sweeping across the front to the other side.
        boolean opposite = Double.isFinite(target) && Math.abs(requested - target) > Math.PI;
        boolean inGap = requested < minAngle || requested > maxAngle;
        boolean atOppositeEdge = opposite && (requested < minAngle + HYSTERESIS
                || requested > maxAngle - HYSTERESIS);
        if (inGap || atOppositeEdge) {
            double side = Double.isFinite(target) && Math.abs(target) > 1e-9 ? target : requested;
            target = side > 0 ? maxAngle : minAngle;
            state = State.BOUNDARY_HOLD;
        } else {
            target = requested;
            state = State.TRACKING;
        }
        command(center + sign * target / RADIANS_PER_POSITION);
    }

    /** Manual position steps in the tuning OpMode use the same PWM and direction settings. */
    public void setTuningPosition(double requestedPosition) {
        if (!Double.isFinite(requestedPosition)) return;
        double angle = sign * (requestedPosition - center) * RADIANS_PER_POSITION;
        target = Math.max(minAngle, Math.min(maxAngle, angle));
        command(center + sign * target / RADIANS_PER_POSITION);
    }

    private void command(double requestedPosition) {
        position = Math.max(0.0, Math.min(1.0, requestedPosition));
        servo.setPosition(position);
        servo2.setPosition(reverseSecondServo ? 1.0 - position : position);
    }

    /** Stop issuing commands. The servos may still hold the last position. */
    public void stop() {
        state = State.DISABLED;
        target = Double.NaN;
    }

    public State getState() { return state; }
    public double getTargetAngleRadians() { return target; }
    public double getCommandedPosition() { return position; }
}
