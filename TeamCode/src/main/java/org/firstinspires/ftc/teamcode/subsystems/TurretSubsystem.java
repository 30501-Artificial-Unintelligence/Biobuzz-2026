package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;

import static org.firstinspires.ftc.teamcode.subsystems.TurretCalibration.*;

/** Match tracking homes on the reed. Manual encoder calibration remains independent. */
public final class TurretSubsystem {
    public enum State { DISABLED, CLEARING, SEEKING, RETURNING, TRACKING, UNCALIBRATED, START_NEAR_FORWARD, FAULT }

    private final CRServo first, second;
    private final AnalogInput encoder;
    private final TouchSensor touch;
    private final DigitalChannel digital;
    private boolean homed, searching, returning, armed, lastActive, invertAtStart;
    private double offset, entry, previousAngle, searchStartAngle, edgeReference;
    private long started, changed;
    private int driveSign;
    private static final long DEBOUNCE_NS = 25_000_000L;
    private final TurretCalibration calibration;
    private double zero, angle, error = Double.NaN, power;
    private double integral, velocity, dt, watchAngle;
    private long lastSample, watchStart, settledSince;
    private int encoderSign, watchDirection;
    private boolean initialized, pwmDisabled;
    private State state = State.DISABLED;
    private String fault = "", motionWarning = "";
    private double lastValidVolts = Double.NaN, rawSampleVolts = Double.NaN;
    // Measured peak sustained speed ~500 deg/s. Allow for repeated hub ADC samples.
    private static final double SPEED_LIMIT_DPS = 900, SAMPLE_SLACK_DEG = 3;
    private static final double VELOCITY_TAU_S = 0.035;
    private int rejectedSamples, rejectionStreak;
    private double rejectedVolts;

    public int getRejectedSamples() { return rejectedSamples; }
    public boolean isSampleRejected() { return rejectionStreak != 0; }
    public double getRawSampleVolts() { return rawSampleVolts; }

    public TurretSubsystem(HardwareMap map) {
        first = map.get(CRServo.class, "turretServo");
        second = map.get(CRServo.class, "turretServo2");
        encoder = map.get(AnalogInput.class, ENCODER_NAME);
        touch = map.tryGet(TouchSensor.class, "turretHome");
        digital = touch == null ? map.tryGet(DigitalChannel.class, "turretHome") : null;
        if (digital != null) digital.setMode(DigitalChannel.Mode.INPUT);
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
        trimActive = false;
        if (searching) {
            // A cancelled search has no absolute heading. Discard its temporary origin.
            zero = calibration.centerVolts();
            angle = velocity = offset = 0;
            initialized = false;
        }
        profiling = false;
        searching = returning = homed = false;
        integral = 0;
        motionWarning = "";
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
        offset = 0;
        zero = volts;
        lastValidVolts = volts;
        initialized = false;
        angle = velocity = 0;
        state = State.DISABLED;
        fault = "";
        return true;
    }

    private boolean sample(long now) {
        return state != State.FAULT && readEncoder(now);
    }

    /** Abs Encoder Test only. Keep counting turns with PWM off until the driver acknowledges. */
    public void observeTestFault(boolean acknowledge) {
        if (state != State.FAULT) return;
        disablePwm();
        if (!initialized) {
            // A gap or bad signal makes the shaft turn ambiguous. Require physical forward.
            if (!acknowledge) return;
            angle = offset = velocity = 0;
            state = State.DISABLED;
            fault = "";
        }
        if (!readEncoder(System.nanoTime()) || !acknowledge) return;
        state = State.DISABLED;
        fault = "";
    }

    private boolean encoderFault(String reason) {
        initialized = false;
        return fail(reason);
    }

    private boolean readEncoder(long now) {
        if (!validVoltage(zero)) {
            stop();
            state = State.UNCALIBRATED;
            return false;
        }
        int sign = ENCODER_SIGN;
        if (sign != 1 && sign != -1) return encoderFault("ENCODER_SIGN must be +1 or -1");
        double volts = encoder.getVoltage();
        rawSampleVolts = volts;
        if (!validVoltage(volts)) {
            // Keep the exact failed sample even if the signal recovers before telemetry.
            return encoderFault(String.format(java.util.Locale.US, "Encoder V before / fault: %.4f / %.4f",
                    lastValidVolts, volts));
        }
        double next = unwrapDegrees(volts, zero, sign, angle - offset) + offset;
        if (!Double.isFinite(next)) return encoderFault("Invalid encoder angle");
        if (!initialized) {
            // One voltage repeats every 227.37 deg. This check cannot detect a full shaft turn.
            if (!searching && Math.abs(next) > 30) {
                stop();
                state = State.START_NEAR_FORWARD;
                return false;
            }
            encoderSign = sign;
            initialized = true;
            dt = velocity = filteredSpeed = 0;
        } else {
            dt = (now - lastSample) * 1e-9;
            // Compare after unwrapping. Never advance time or origin for an outlier.
            // At 120 ms the acceptance radius is still below half an encoder turn.
            if (dt > 0.120 || sign != encoderSign) return encoderFault("Lost turn reference");
            double delta = next - angle;
            // A repeated ADC value must not become plausible just because time passed.
            if ((rejectionStreak > 0 && Math.abs(volts - rejectedVolts) < 0.002)
                    || Math.abs(delta) > SAMPLE_SLACK_DEG + SPEED_LIMIT_DPS * dt) {
                rejectedVolts = volts;
                rejectedSamples++;
                rejectionStreak++;
                settledSince = 0;
                if (rejectionStreak >= 3 || dt >= 0.040) {
                    return encoderFault("Repeated encoder jumps. Check signal and face forward.");
                }
                // Skip the control update. Keep the last output for a brief ADC glitch.
                return false;
            }
            velocity = dt > 0 ? delta / dt : 0;
            filteredSpeed += dt / (VELOCITY_TAU_S + dt) * (velocity - filteredSpeed);
        }
        rejectionStreak = 0;
        lastValidVolts = volts;
        angle = next;
        lastSample = now;
        return true;
    }

    /** Keep the turn count current without energizing either servo. */
    public void observe() {
        stop();
        sample(System.nanoTime());
    }

    public boolean hasHomeSwitch() { return touch != null || digital != null; }

    public boolean homeActive() {
        return hasHomeSwitch() && ((touch != null ? touch.isPressed() : !digital.getState()) != INVERT_HOME_SWITCH);
    }

    /** Nonblocking match entry point. Call once per loop. stop() requires a fresh home. */
    public void trackHomed(double radians) {
        long now = System.nanoTime();
        if (state == State.FAULT) return;
        if (!Double.isFinite(radians)) { stop(); return; }
        if (!homed && !returning) {
            seekReference(now);
            return;
        }
        if (!sample(now)) return;
        if (returning) {
            if (now - started > 6_000_000_000L) { fail("Forward return timed out"); return; }
            control(0, now, false);
            if (state == State.FAULT) return;
            if (isAligned()) {
                returning = false;
                homed = true;
                settledSince = 0; // Require a fresh settle at the actual match target.
            }
            state = State.RETURNING;
            return;
        }
        control(radians, now, false);
    }

    private void seekReference(long now) {
        if (!hasHomeSwitch()) { fail("Missing digital turretHome"); return; }
        double speed = Math.min(MAX_POWER, HOME_POWER);
        if (!(speed > 0 && speed <= 0.25 && MAX_POWER <= 1
                && (SERVO_SIGN == 1 || SERVO_SIGN == -1) && Double.isFinite(HOME_CCW_ENTRY_DEG))) {
            fail("Check home power, angle and signs");
            return;
        }
        boolean active = homeActive();
        if (!searching) {
            stop();
            searching = true;
            initialized = armed = false;
            driveSign = SERVO_SIGN;
            invertAtStart = INVERT_HOME_SWITCH;
            edgeReference = HOME_CCW_ENTRY_DEG;
            // Choose an arbitrary voltage origin. Absolute heading comes from the reed.
            zero = ENCODER_MIN_VOLTS;
            angle = offset = velocity = 0;
            started = changed = now;
            lastActive = active;
            if (!sample(now)) return;
            previousAngle = searchStartAngle = angle;
        } else if (!sample(now)) return;
        if (driveSign != SERVO_SIGN || invertAtStart != INVERT_HOME_SWITCH) {
            fail("Homing settings changed. Restart");
            return;
        }
        if (now - started > 20_000_000_000L || angle - searchStartAngle > 380) {
            fail("Home switch not found");
            return;
        }
        if (!armed && angle - searchStartAngle > 20) { fail("Home switch stuck active"); return; }
        if (active != lastActive) {
            changed = now;
            lastActive = active;
            if (active) entry = (angle + previousAngle) / 2;
        }
        previousAngle = angle;
        boolean stable = now - changed >= DEBOUNCE_NS;
        if (!armed && !active && stable) armed = true;
        state = armed ? State.SEEKING : State.CLEARING;
        // If already inside, clear CCW and continue to the next CCW entry.
        // Stop while confirming contact so a narrow pulse isn't driven through.
        if (armed && active && stable) {
            offset = edgeReference - entry;
            angle += offset;
            searching = false;
            returning = true;
            started = now;
            watchStart = 0;
            state = State.RETURNING;
            drive(0);
            return;
        }
        boolean move = armed ? !active : active && stable;
        guardedDrive(move ? speed : 0, driveSign, now, false);
    }

    /** Manual encoder test only. Uses the saved forward voltage without seeking the switch. */
    public void setTargetAngleRadians(double radians) {
        trackTarget(radians, false);
    }

    /** Only for the hold-to-run Abs Encoder Test. Sensor faults still cut power. */
    public void trackForTuning(double radians) {
        trackTarget(radians, true);
    }

    private void trackTarget(double radians, boolean tuning) {
        long now = System.nanoTime();
        if (!sample(now)) return;
        if (!Double.isFinite(radians)) { stop(); return; }
        control(radians, now, tuning);
    }

    public interface TrackingTestController {
        double command(double angleDeg, double speedDegSec, double dtSec);
    }

    /** Sample and actuate in the same loop. Only used by the moving-target test. */
    public void characterizeTracking(TrackingTestController controller) {
        long now = System.nanoTime();
        if (!sample(now)) {
            if (isSampleRejected()) disablePwm();
            return;
        }
        double command = controller.command(angle, filteredSpeed, dt);
        int sign = SERVO_SIGN;
        if (!Double.isFinite(command) || Math.abs(command) > 0.10 || Math.abs(sign) != 1) {
            fail("Invalid tracking test power/sign");
            return;
        }
        state = State.TRACKING;
        guardedDrive(command, sign, now, true);
    }

    /** Open-loop diagnostic only. Zero keeps neutral PWM active for braking measurements. */
    public void characterizePower(double power) {
        if (!sample(System.nanoTime())) return;
        int sign = SERVO_SIGN;
        if (!Double.isFinite(power) || Math.abs(power) > 0.20 || Math.abs(sign) != 1) {
            fail("Invalid characterization power/sign");
            return;
        }
        state = State.TRACKING;
        drive(power * sign);
    }

    public double getSampledVoltage() { return lastValidVolts; }
    public double getVelocityDegSec() { return velocity; }

    /** Keep a prescribed, signed path for both 180 degree trials and their returns. */
    public void characterizeStep(double goal, boolean profile, double vmax, double accel,
                                 double kp, double kd, double kv) {
        if (profile) {
            trackProfile(goal, vmax, accel, kp, kd, kv, true);
        } else {
            long now = System.nanoTime();
            if (sample(now)) control(goal, now, true, true);
        }
    }

    // Opt-in profile for fixed-angle moves in Abs Encoder Test only.
    private boolean profiling, startAssisted;
    private double testLeft = 0.065, testRight = 0.075, testLimit = 0.10, testTolerance = 1.0;
    private double trimSeconds = 0.035, trimRange = 5;
    private int trimCount;
    private double retryDelay;
    private boolean adaptiveTrim, trimActive;
    private long trimStartNs, neutralUntilNs;
    private int trimRequestedMs;
    private double trimPower, trimAppliedMs = Double.NaN;

    public void setAdaptiveTrim(boolean enabled) { adaptiveTrim = enabled; }
    public int getTrimRequestedMs() { return trimRequestedMs; }
    public double getTrimAppliedMs() { return trimAppliedMs; }
    public boolean isTrimActive() { return trimActive; }

    // Nominal durations from PULSE, which also checks elapsed time on the next loop.
    // Positive error is CCW. Never add measured loop overhead to these durations.
    static int correctionMs(double degrees) {
        double magnitude = Math.abs(degrees);
        if (magnitude <= 2) return degrees > 0 ? 50 : 60;
        if (magnitude <= 3) return degrees > 0 ? 60 : 70;
        if (magnitude <= 4) return 70;
        if (magnitude <= 5) return 80;
        return 90;
    }

    private void endTrim() {
        drive(0);
        long edge = System.nanoTime();
        trimAppliedMs = (edge - trimStartNs) * 1e-6;
        trimActive = false;
        neutralUntilNs = edge + 300_000_000L;
        stillTime = boostTime = 0;
        watchStart = settledSince = 0;
    }

    public int getTrimCount() { return trimCount; }

    /** Instance-local test parameters. Never write to match calibration. */
    public void setProfileTuning(double left, double right, double limit, double tolerance,
                                 double trimMs, double trimDegrees) {
        testLeft = left;
        testRight = right;
        testLimit = limit;
        testTolerance = tolerance;
        trimSeconds = trimMs / 1000;
        trimRange = trimDegrees;
    }
    private double profileMaxSpeed, profileAcceleration;
    private double profileStart, profileGoal, profileTime, reference, referenceSpeed;
    private double filteredSpeed, stillTime, boostTime;

    public double getReferenceDegrees() { return reference; }
    public double getReferenceSpeed() { return referenceSpeed; }
    public double getFilteredSpeed() { return filteredSpeed; }

    /** Rest-to-rest trapezoid, triangular when the move is too short to reach cruise speed. */
    private void advanceProfile(double vmax, double accel) {
        double distance = Math.abs(profileGoal - profileStart);
        double direction = Math.signum(profileGoal - profileStart);
        double peak = Math.min(vmax, Math.sqrt(distance * accel));
        double ramp = peak / accel;
        double brakeAt = peak > 0 ? distance / peak : 0;
        double remaining = brakeAt + ramp - profileTime;
        if (remaining <= 0) {
            reference = profileGoal;
            referenceSpeed = 0;
        } else if (profileTime < ramp) {
            referenceSpeed = direction * accel * profileTime;
            reference = profileStart + 0.5 * referenceSpeed * profileTime;
        } else if (profileTime < brakeAt) {
            referenceSpeed = direction * peak;
            reference = profileStart + referenceSpeed * (profileTime - ramp / 2);
        } else {
            referenceSpeed = direction * accel * remaining;
            reference = profileGoal - 0.5 * referenceSpeed * remaining;
        }
    }

    public void trackProfileForTuning(double goalDeg, double vmax, double accel,
                                      double kp, double kd, double kv) {
        trackProfile(goalDeg, vmax, accel, kp, kd, kv, false);
    }

    private void trackProfile(double goalDeg, double vmax, double accel, double kp,
                              double kd, double kv, boolean absolutePath) {
        long now = System.nanoTime();
        if (!sample(now)) {
            // Never stretch a pulse through a rejected sample or re-enable a faulted port.
            if (trimActive && state == State.TRACKING) endTrim();
            return;
        }
        double left = testLeft, right = testRight, tolerance = testTolerance;
        double limit = Math.min(MAX_POWER, testLimit);
        int sign = SERVO_SIGN;
        if (!(trimSeconds >= 0 && trimSeconds <= 0.12 && trimRange >= 0 && trimRange <= 15
                && testLimit > 0 && testLimit <= 1 && MAX_POWER <= 1 && Double.isFinite(goalDeg)
                && vmax > 0 && accel > 0 && kp > 0 && kd >= 0 && kv >= 0
                && left >= 0 && right >= 0 && Double.isFinite(vmax + accel + kp + kd + kv + left + right)
                && limit > 0 && limit <= 1 && tolerance > 0 && tolerance <= 10
                && (sign == 1 || sign == -1))) {
            fail("Check profile settings");
            return;
        }
        // Pick the nearest equivalent angle once, including across the encoder wrap.
        double goalChange = goalDeg - profileGoal;
        if (!profiling || Math.abs(absolutePath ? goalChange : Math.IEEEremainder(goalChange, 360)) > 1e-6) {
            profileMaxSpeed = vmax;
            profileAcceleration = accel;
            startAssisted = false;
            trimActive = false;
            trimRequestedMs = 0;
            trimAppliedMs = Double.NaN;
            neutralUntilNs = 0;
            trimCount = 0;
            profileStart = angle;
            profileGoal = absolutePath ? goalDeg : angle + Math.IEEEremainder(goalDeg - angle, 360);
            profileTime = retryDelay = stillTime = boostTime = 0;
            settledSince = watchStart = 0;
            motionWarning = "";
            profiling = true;
        } else {
            profileTime += dt;
        }
        // Latch limits for the move so a live edit cannot jump the reference.
        advanceProfile(profileMaxSpeed, profileAcceleration);
        state = State.TRACKING;
        error = profileGoal - angle;
        boolean slow = Math.abs(filteredSpeed) < 5;
        retryDelay = Math.max(0, retryDelay - dt);
        if (trimActive) {
            // Latch the pulse while moving. Stop early on arrival, reversal or a limit change.
            if (!adaptiveTrim || Math.abs(error) <= tolerance || error * trimPower <= 0
                    || Math.abs(trimPower) > limit || now - trimStartNs >= trimRequestedMs * 1_000_000L) {
                endTrim();
            } else {
                guardedDrive(trimPower, sign, now, true);
            }
            return;
        }
        if (neutralUntilNs != 0 && now < neutralUntilNs) {
            guardedDrive(0, sign, now, true);
            return;
        }
        if (Math.abs(error) <= tolerance) {
            stillTime = boostTime = 0;
            if (!slow || reference != profileGoal) settledSince = 0;
            else if (settledSince == 0) settledSince = now;
            guardedDrive(0, sign, now, true);
            return;
        }
        settledSince = 0;
        double effort = kp * (reference - angle) + kd * (referenceSpeed - filteredSpeed)
                + kv * referenceSpeed;
        // A continuous kS on every reversal made the turret hunt. Only assist
        // motion from rest. Let each correction coast before considering another.
        boolean trim = Math.abs(error) <= trimRange;
        if (adaptiveTrim && trim && slow && reference == profileGoal) {
            // Replicate the open-loop test from rest. Keep PID out of the pulse and coast.
            boostTime = 0;
            stillTime += dt;
            if (stillTime >= 0.12 && trimCount < 3) {
                trimPower = error > 0 ? Math.min(limit, left) : -Math.min(limit, right);
                if (trimPower != 0) {
                    trimRequestedMs = correctionMs(error);
                    trimAppliedMs = Double.NaN;
                    guardedDrive(trimPower, sign, now, true);
                    trimStartNs = System.nanoTime();
                    trimActive = true;
                    trimCount++;
                    return;
                }
            }
            guardedDrive(0, sign, now, true);
            return;
        }
        if (Math.abs(filteredSpeed) > 12) startAssisted = false;
        if (!slow || effort * error <= 0) {
            stillTime = boostTime = 0;
        } else if (boostTime <= 0) {
            stillTime += dt;
            if (stillTime >= 0.12 && retryDelay <= 0) {
                if (trim && !adaptiveTrim && trimSeconds > 0 && trimCount < 3) {
                    boostTime = trimSeconds;
                    trimCount++;
                } else if (!trim && !startAssisted) {
                    startAssisted = true;
                    boostTime = 0.10;
                }
                retryDelay = boostTime + 0.30;
                stillTime = 0;
            }
        }
        if (boostTime > 0) {
            effort = effort > 0 ? Math.max(left, effort) : Math.min(-right, effort);
            boostTime -= dt;
        }
        if (!Double.isFinite(effort)) { fail("Invalid profile output"); return; }
        guardedDrive(Math.max(-limit, Math.min(limit, effort)), sign, now, true);
    }

    private void control(double radians, long now, boolean tuning) {
        double target = Math.toDegrees(Math.atan2(Math.sin(radians), Math.cos(radians)));
        control(target, now, tuning, false);
    }

    private void control(double target, long now, boolean tuning, boolean absolutePath) {
        if (profiling) {
            trimActive = false;
            profiling = false;
            error = Double.NaN;
            settledSince = watchStart = 0;
        }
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
        double previous = error;
        error = absolutePath ? target - angle : Math.IEEEremainder(target - angle, 360.0);
        if (Math.abs(error) <= tolerance) {
            motionWarning = "";
            integral = 0;
            watchStart = 0;
            if (settledSince == 0) settledSince = now;
            drive(0);
            return;
        }
        settledSince = 0;
        if (i == 0 || !Double.isFinite(previous) || previous * error <= 0) integral = 0;
        // Derivative on measurement avoids a kick when switching goals.
        double base = p * error - d * filteredSpeed;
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
        guardedDrive(command, sign, now, tuning);
    }

    private void guardedDrive(double command, int sign, long now, boolean tuning) {
        int direction = command > 0 ? 1 : -1;
        if (command == 0) {
            motionWarning = "";
            watchStart = 0;
        } else if (watchStart == 0 || direction != watchDirection) {
            watchStart = now;
            watchAngle = angle;
            watchDirection = direction;
            motionWarning = "";
        } else if ((angle - watchAngle) * direction < -5) {
            motionWarning = "Wrong direction. Check servo and encoder signs";
        } else if (now - watchStart >= 600_000_000L) {
            motionWarning = (angle - watchAngle) * direction < 0.5 ? "No encoder progress" : "";
            watchAngle = angle;
            watchStart = now;
        }
        if (!tuning && !motionWarning.isEmpty()) {
            fail(motionWarning);
            return;
        }
        drive(sign * command);
    }

    public boolean isAligned() {
        return state == State.TRACKING && settledSince != 0 && lastSample - settledSince >= 80_000_000L;
    }

    public State getState() { return state; }
    public String getMotionWarning() { return motionWarning; }
    public String getFault() { return fault; }
    public double getAngleDegrees() { return initialized && !searching ? angle : Double.NaN; }
    public double getErrorDegrees() { return error; }
    public double getPower() { return power; }
    public double getVoltage() { return encoder.getVoltage(); }
    public double getZero() { return zero; }
}

