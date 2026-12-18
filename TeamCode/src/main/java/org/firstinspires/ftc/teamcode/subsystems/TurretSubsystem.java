package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/** Open-loop dual SWYFT turret. All reported values are commands, not measurements. */
public final class TurretSubsystem {
    public enum State { DISABLED, TRACKING, BOUNDARY_HOLD }

    private static final double TRAVEL = TurretCalibration.TURRET_TRAVEL_RAD;
    private static final double HYSTERESIS = Math.toRadians(3.0);

    private final ServoImplEx servo;
    private final ServoImplEx servo2;
    private final boolean reverseSecondServo = TurretCalibration.REVERSE_SECOND_SERVO;
    private final int sign = TurretCalibration.SERVO_SIGN;
    private final double center;
    private final double midpoint;
    private State state = State.DISABLED;
    private double target = Double.NaN;
    private double position = Double.NaN;
    private boolean pwmDisabled;
    private double appliedPreload = 0.010;

    public TurretSubsystem(HardwareMap hardwareMap) {
        TurretCalibration.loadServoCenter(hardwareMap);
        center = TurretCalibration.SERVO_CENTER;
        midpoint = sign * (0.5 - center) * TRAVEL;
        if (!(center > 0 && center < 1) || (sign != 1 && sign != -1)) {
            throw new IllegalArgumentException("Check SERVO_CENTER (0..1) and SERVO_SIGN (+1 or -1)");
        }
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
        // The slip ring imposes no cable limit. Wrap about the middle of
        // servo travel so a center trim can put a reachable angle past 180 deg.
        double relative = Math.atan2(Math.sin(radians - midpoint), Math.cos(radians - midpoint));
        double previous = target - midpoint;
        double half = TRAVEL / 2.0;
        // Avoid switching ends repeatedly as the requested direction crosses the gap.
        boolean opposite = Double.isFinite(previous) && Math.abs(relative - previous) > Math.PI;
        boolean holdEdge = opposite && Math.abs(relative) > half - HYSTERESIS;
        if (Math.abs(relative) > half + 1e-12 || holdEdge) {
            double side = Double.isFinite(previous) && Math.abs(previous) > 1e-9 ? previous : relative;
            target = midpoint + Math.copySign(half, side);
            state = State.BOUNDARY_HOLD;
        } else {
            target = midpoint + relative;
            state = State.TRACKING;
        }
        command(center + sign * target / TRAVEL);
    }

    /** Manual position steps in the tuning OpMode use the same PWM and direction settings. */
    public void setTuningPosition(double requestedPosition) {
        if (!Double.isFinite(requestedPosition)) return;
        command(requestedPosition);
        target = sign * (position - center) * TRAVEL;
    }

    private void command(double requestedPosition) {
        position = Math.max(0.0, Math.min(1.0, requestedPosition));
        servo.setPosition(position);
        appliedPreload = getConfiguredPreload();
        double secondPosition = (reverseSecondServo ? 1.0 - position : position) + appliedPreload;
        servo2.setPosition(Math.max(0.0, Math.min(1.0, secondPosition)));
        if (pwmDisabled) {
            servo.setPwmEnable();
            servo2.setPwmEnable();
            pwmDisabled = false;
        }
    }

    /** Stop issuing commands. The servos may still hold the last position. */
    public void stop() {
        state = State.DISABLED;
        target = Double.NaN;
    }

    /** Release both servo channels until the next position command. */
    public void disablePwm() {
        servo.setPwmDisable();
        servo2.setPwmDisable();
        pwmDisabled = true;
    }

    private double getConfiguredPreload() {
        double preload = TurretCalibration.SERVO_PRELOAD;
        return Double.isFinite(preload) ? Math.max(0.0, Math.min(0.020, preload)) : appliedPreload;
    }

    public void refreshTuningPreload() {
        if (Double.isFinite(position) && getConfiguredPreload() != appliedPreload) command(position);
    }

    public double getAppliedPreload() { return appliedPreload; }
    public State getState() { return state; }
    public double getTargetAngleRadians() { return target; }
    public double getCommandedPosition() { return position; }
}
