package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;

import static org.firstinspires.ftc.teamcode.subsystems.TurretCalibration.*;

/** Sample once per loop, including when manually aiming. Start physically near forward. */
public final class TurretSubsystem {
    public enum State { DISABLED, TRACKING, UNCALIBRATED, START_NEAR_FORWARD, FAULT }

    private final CRServo first, second;
    private final AnalogInput encoder;
    private final TurretCalibration calibration;
    private double zero, angle, error = Double.NaN, power;
    private double integral, velocity, dt, watchAngle;
    private long lastSample, watchStart, settledSince;
    private int encoderSign, watchDirection;
    private boolean initialized, pwmDisabled;
    private State state = State.DISABLED;
    private String fault = "";
    private double lastValidVolts = Double.NaN;

    public TurretSubsystem(HardwareMap map) {
        first = map.get(CRServo.class, "turretServo");
        second = map.get(CRServo.class, "turretServo2");
        encoder = map.get(AnalogInput.class, ENCODER_NAME);
        calibration = new TurretCalibration(map);
        zero = calibration.centerVolts();
        first.setDirection(DcMotorSimple.Direction.FORWARD);
        second.setDirection(DcMotorSimple.Direction.FORWARD);
        disablePwm();
    }

    private static void pwm(CRServo servo, boolean enabled) {
        if (!(servo instanceof PwmControl)) return;
        if (enabled) ((PwmControl) servo).setPwmEnable();
        else ((PwmControl) servo).setPwmDisable();
    }

    private void drive(double command) {
        power = command;
        first.setPower(command);
        second.setPower(command);
        if (pwmDisabled) {
            pwm(first, true);
            pwm(second, true);
            pwmDisabled = false;
        }
    }

    public void disablePwm() {
        if (pwmDisabled) return;
        first.setPower(0);
        second.setPower(0);
        power = 0;
        pwm(first, false);
        pwm(second, false);
        pwmDisabled = true;
    }

    public void stop() {
        disablePwm();
        integral = 0;
        watchStart = settledSince = 0;
        error = Double.NaN;
        if (state != State.FAULT) state = State.DISABLED;
    }

    private boolean fail(String reason) {
        fault = reason;
        state = State.FAULT;
        stop();
        return false;
    }

    public boolean saveForward() {
        stop();
        double volts = encoder.getVoltage();
        if (!calibration.saveForward(volts)) return false;
        zero = volts;
        lastValidVolts = volts;
        initialized = false;
        angle = velocity = 0;
        state = State.DISABLED;
        fault = "";
        return true;
    }

    private boolean sample(long now) {
        if (state == State.FAULT) return false;
        if (!validVoltage(zero)) {
            stop();
            state = State.UNCALIBRATED;
            return false;
        }
        int sign = ENCODER_SIGN;
        if (sign != 1 && sign != -1) return fail("ENCODER_SIGN must be +1 or -1");
        double volts = encoder.getVoltage();
        if (!validVoltage(volts)) {
            // Keep the exact failed sample even if the signal recovers before telemetry.
            return fail(String.format(java.util.Locale.US, "Encoder V before / fault: %.4f / %.4f",
                    lastValidVolts, volts));
        }
        lastValidVolts = volts;
        double next = unwrapDegrees(volts, zero, sign, angle);
        if (!Double.isFinite(next)) return fail("Invalid encoder angle");
        if (!initialized) {
            // One voltage repeats every 227.37 deg. This check cannot detect a full shaft turn.
            if (Math.abs(next) > 30) {
                stop();
                state = State.START_NEAR_FORWARD;
                return false;
            }
            encoderSign = sign;
            initialized = true;
            dt = velocity = 0;
        } else {
            dt = (now - lastSample) * 1e-9;
            if (dt > 0.15 || sign != encoderSign) return fail("Lost turn reference. Recenter and restart");
            velocity = dt > 0 ? (next - angle) / dt : 0;
        }
        angle = next;
        lastSample = now;
        return true;
    }

    /** Keep the turn count current without energizing either servo. */
    public void observe() {
        stop();
        sample(System.nanoTime());
    }

    public void setTargetAngleRadians(double radians) {
        long now = System.nanoTime();
        if (!sample(now)) return;
        if (!Double.isFinite(radians)) { stop(); return; }
        double p = kP, i = kI, d = kD, left = kS_LEFT, right = kS_RIGHT;
        double limit = MAX_POWER, tolerance = TOLERANCE_DEG;
        int sign = SERVO_SIGN;
        if (!(limit > 0 && limit <= 1 && tolerance > 0 && tolerance <= 10
                && p >= 0 && i >= 0 && d >= 0 && left >= 0 && right >= 0
                && Double.isFinite(p + i + d + left + right) && (sign == 1 || sign == -1))) {
            fail("Check Panels settings");
            return;
        }
        state = State.TRACKING;
        double target = Math.toDegrees(Math.atan2(Math.sin(radians), Math.cos(radians)));
        double previous = error;
        error = Math.IEEEremainder(target - angle, 360.0);
        if (Math.abs(error) <= tolerance) {
            integral = 0;
            watchStart = 0;
            if (settledSince == 0) settledSince = now;
            drive(0);
            return;
        }
        settledSince = 0;
        if (i == 0 || !Double.isFinite(previous) || previous * error <= 0) integral = 0;
        // Derivative on measurement avoids a kick when switching goals.
        double base = p * error - d * velocity;
        double candidate = integral + i * error * dt;
        double available = Math.max(0, limit - (error > 0 ? left : right));
        if (Math.abs(base + candidate) <= available || candidate * error < 0) {
            integral = Math.max(-limit, Math.min(limit, candidate));
        }
        double effort = base + integral;
        // With zero PID gains allow breakaway testing using kS alone.
        if (effort == 0 && p == 0 && i == 0 && d == 0) effort = error > 0 ? left : -right;
        else if (effort != 0) effort += effort > 0 ? left : -right;
        if (!Double.isFinite(effort)) { fail("Invalid PID output"); return; }
        double command = Math.max(-limit, Math.min(limit, effort));
        int direction = command > 0 ? 1 : -1;
        if (command == 0) watchStart = 0;
        else if (watchStart == 0 || direction != watchDirection) {
            watchStart = now;
            watchAngle = angle;
            watchDirection = direction;
        } else if ((angle - watchAngle) * direction < -5) {
            fail("Wrong direction. Check servo and encoder signs");
            return;
        } else if (now - watchStart >= 600_000_000L) {
            if ((angle - watchAngle) * direction < 0.5) { fail("No encoder progress"); return; }
            watchAngle = angle;
            watchStart = now;
        }
        drive(sign * command);
    }

    public boolean isAligned() {
        return state == State.TRACKING && settledSince != 0 && lastSample - settledSince >= 80_000_000L;
    }

    public State getState() { return state; }
    public String getFault() { return fault; }
    public double getAngleDegrees() { return initialized ? angle : Double.NaN; }
    public double getErrorDegrees() { return error; }
    public double getPower() { return power; }
    public double getVoltage() { return encoder.getVoltage(); }
    public double getZero() { return zero; }
}
