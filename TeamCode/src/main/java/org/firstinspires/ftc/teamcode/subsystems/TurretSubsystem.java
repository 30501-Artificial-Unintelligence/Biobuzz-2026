package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorController;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.TouchSensor;
import java.util.concurrent.atomic.AtomicReference;

import static org.firstinspires.ftc.teamcode.subsystems.TurretCalibration.*;

/** Incremental feedback on the intermediate shaft. Positive turret motion is CCW. */
public final class TurretSubsystem {
    public enum State { DISABLED, SEEKING, SEEKING_SLOW, RETURNING, TRACKING, TEST, RECOVERING, FAULT }
    private final CRServo first, second;
    private final DcMotorController counter;
    private final TouchSensor touch;
    private final DigitalChannel digital;
    private State state = State.DISABLED;
    private String fault = "", warning = "";
    private boolean inHomedUpdate;
    private int retries;
    private boolean slowRetry;
    private long retryAt, healthySince;

    private boolean disabled, homed, inverted, checkRelease;
    private boolean brakingHome;
    private double captureAngle, lowestAngle, coastDegrees;
    private int ticks, driveSign, watchDirection;
    private long lastSample, stillSince, settledSince, watchStart, started;
    private double angle, scale, dt, velocity, power, integral, watchAngle, previousAngle;
    private double edge, searchStart, error = Double.NaN;

    private final boolean calibratedHome;

    // Keep existing autos on their previous settings until individually validated.
    public TurretSubsystem(HardwareMap map) {
        this(map, false);
    }

    public static TurretSubsystem withCalibratedHome(HardwareMap map) {
        return new TurretSubsystem(map, true);
    }

    private double configuredEntry() {
        return calibratedHome ? HOME_CW_ENTRY_DEG : LEGACY_HOME_CW_ENTRY_DEG;
    }

    private TurretSubsystem(HardwareMap map, boolean calibratedHome) {
        this.calibratedHome = calibratedHome;
        DcMotor port = map.get(DcMotor.class, ENCODER_MOTOR);
        if (port.getPortNumber() != ENCODER_PORT)
            throw new IllegalArgumentException(ENCODER_MOTOR + " must own encoder port " + ENCODER_PORT);
        // Bypass the SDK motor direction: shooter sets REVERSE, standalone tests may not.
        counter = port.getController();
        first = map.get(CRServo.class, "turretServo");
        second = map.get(CRServo.class, "turretServo2");
        first.setDirection(DcMotorSimple.Direction.FORWARD);
        second.setDirection(DcMotorSimple.Direction.FORWARD);
        disablePwm();
        touch = map.tryGet(TouchSensor.class, "turretHome");
        digital = touch == null ? map.tryGet(DigitalChannel.class, "turretHome") : null;
        if (digital != null) digital.setMode(DigitalChannel.Mode.INPUT);
        resetReference();
    }

    private void resetReference() {
        scale = degreesPerTick();
        driveSign = SERVO_SIGN;
        inverted = INVERT_HOME_SWITCH;
        edge = configuredEntry();
        ticks = counter.getMotorCurrentPosition(ENCODER_PORT);
        angle = velocity = dt = 0;
        lastSample = stillSince = 0;
        homed = checkRelease = brakingHome = false;
        coastDegrees = 0;
        fault = warning = "";
        retries = 0;
        slowRetry = false;
        retryAt = healthySince = 0;
        state = State.DISABLED;
    }

    private static void pwm(CRServo servo, boolean enable) {
        if (!(servo instanceof PwmControl)) return;
        if (enable) ((PwmControl) servo).setPwmEnable();
        else ((PwmControl) servo).setPwmDisable();
    }

    private void drive(double command) {
        power = command * driveSign;
        first.setPower(power);
        second.setPower(power);
        if (disabled) {
            pwm(first,true);
            pwm(second,true);
            disabled = false;
        }
    }

    public void disablePwm() {
        if (disabled) return;
        first.setPower(0);
        second.setPower(0);
        power = 0;
        pwm(first,false);
        pwm(second,false);
        disabled = true;
    }

    private void neutral() {
        disablePwm();
        error = Double.NaN;
        integral = 0;
        brakingHome = false;
        settledSince = watchStart = 0;
        if (state != State.FAULT) state = State.DISABLED;
    }

    public void stop() {
        neutral();
        homed = checkRelease = false;
    }

    /** Software origin only. Never reset, configure or power the shooter motor. */
    public void zeroForTest() {
        stop();
        resetReference();
    }

    public void requestHome() { zeroForTest(); }

    private boolean fail(String reason) {
        fault = reason;
        state = State.FAULT;
        stop();
        return false;
    }

    // A frozen counter looks like a jam. Retry at slow search power and
    // recover the reference at the reed before allowing full output again.
    private boolean recover(String reason, long now) {
        if (!inHomedUpdate) return fail(reason);
        neutral();
        homed = checkRelease = false;
        stillSince = healthySince = 0;
        retryAt = now + 1_000_000_000L;
        warning = reason + " (automatic home retry " + (++retries) + ")";
        state = State.RECOVERING;
        return false;
    }

    private boolean sample(long now) {
        if (state == State.FAULT) return false;
        if (!Double.isFinite(scale) || scale != degreesPerTick() || driveSign != SERVO_SIGN
                || (driveSign != 1 && driveSign != -1) || inverted != INVERT_HOME_SWITCH
                || !Double.isFinite(edge) || edge != configuredEntry())
            return fail("Check encoder config and signs, then re-zero");
        int current = counter.getMotorCurrentPosition(ENCODER_PORT);
        // Java int subtraction also handles a signed 32-bit counter rollover.
        double delta = (current - ticks) * scale;
        dt = lastSample == 0 ? 0 : (now-lastSample)*1e-9;
        // Never integrate a discontinuity into the current home reference.
        if (lastSample != 0 && Math.abs(delta) > 3 + 900*dt)
            return recover("Encoder jump/reset",now);
        boolean late = lastSample != 0 && !disabled && dt > .15;
        ticks = current;
        angle += delta;
        if (dt > 0) velocity += dt/(.035+dt)*(delta/dt-velocity);
        if (Math.abs(velocity) >= 5) stillSince = 0;
        else if (stillSince == 0) stillSince = now;
        lastSample = now;
        if (late) {
            if (!inHomedUpdate || !homed) return recover("Control loop timeout",now);
            // A valid sample after a delayed loop still gives absolute displacement.
            integral = 0;
            dt = 0;
            watchStart = settledSince = stillSince = 0;
        }
        return true;
    }

    public void observe() { neutral(); sample(System.nanoTime()); }
    public boolean hasHomeSwitch() { return touch != null || digital != null; }
    public boolean homeActive() {
        return hasHomeSwitch() && ((touch != null ? touch.isPressed() : !digital.getState()) != inverted);
    }

    private void guarded(double u, long now, double testPeak) {
        boolean openLoopTest = testPeak > 0;
        if (!Double.isFinite(u) || Math.abs(u) > 1.0) { fail("Invalid turret power"); return; }
        int direction = u > 0 ? 1 : -1;
        // PID starts immediately. A CW-moving turret needs time to reverse
        // under CCW braking torque. Only allow this on the first home handoff.
        if (brakingHome) {
            lowestAngle = Math.min(lowestAngle, angle);
            coastDegrees = captureAngle - lowestAngle;
            if (u <= 0) {
                brakingHome = false;
            } else if (coastDegrees > 30) {
                recover("Home braking exceeded 30 deg", now);
                return;
            } else if (angle-lowestAngle >= .5) {
                brakingHome = false;
                watchAngle = lowestAngle;
            } else if (now-started >= (calibratedHome ? 300_000_000L : 150_000_000L)) {
                brakingHome = false;
                if (coastDegrees > 5) {
                    recover("Home reversal timeout",now);
                    return;
                }
            }
        }
        // While tracking, braking and chassis turns can move the encoder
        // against servo torque. Only a lack of motion indicates a stall.
        if (state == State.TRACKING && inHomedUpdate) {
            if (Math.abs(u) < .05) {
                watchStart = 0;
            } else if (watchStart == 0 || Math.abs(angle - watchAngle) >= .5) {
                watchAngle = angle;
                watchStart = now;
            } else if (now - watchStart >= 750_000_000L) {
                recover("No encoder progress", now);
                return;
            }
            drive(u);
            return;
        }
        // Below breakaway, zero speed is a valid measurement. Start a fresh
        // progress interval on reaching the test ceiling, excluding the ramp.
        boolean reachedPeak = openLoopTest && Math.abs(u) >= testPeak && Math.abs(power) < testPeak;
        if (u == 0) watchStart = 0;
        else if (watchStart == 0 || direction != watchDirection) {
            watchStart = now;
            watchAngle = angle;
            watchDirection = direction;
        } else if (!brakingHome && (angle-watchAngle)*direction < -5) {
            fail("Wrong direction. Check signs");
            return;
        } else if (reachedPeak) {
            watchStart = now;
            watchAngle = angle;
        } else if (now-watchStart >= 750_000_000L) {
            if ((angle-watchAngle)*direction < .5 && Math.abs(u) >= (openLoopTest ? testPeak : .05)) {
                recover("No encoder progress",now);
                return;
            }
            watchStart = now;
            watchAngle = angle;
        }
        drive(u);
    }

    /** Bounded open-loop characterization. Low commands may intentionally be below breakaway. */
    public void testPower(double u) { testPower(u, .15); }

    public void testPower(double u, double peak) {
        long now = System.nanoTime();
        if (!sample(now)) return;
        if (!(peak >= .15 && peak <= .20 && Math.abs(u) <= peak)) {
            fail("Check test power limit");
            return;
        }
        state = State.TEST;
        guarded(u,now,peak);
    }

    public void testPid(double degrees) {
        long now = System.nanoTime();
        // Use an unwrapped reference for repeatable signed 180 degree tests.
        if (sample(now)) pid(degrees,now,false);
    }

    private void pid(double target, long now, boolean shortest) {
        double p=kP, i=kI, d=kD, left=kS_LEFT, right=kS_RIGHT, limit=MAX_POWER, tol=TOLERANCE_DEG;
        if (!(limit > 0 && limit <= 1.0 && tol > 0 && tol <= 10 && p >= 0 && i >= 0 && d >= 0
                && left >= 0 && right >= 0 && left <= limit && right <= limit
                && Double.isFinite(p+i+d+target))) { fail("Check PID settings"); return; }
        state = State.TRACKING;
        double previous = error;
        error = shortest ? Math.IEEEremainder(target-angle,360) : target-angle;
        if (Math.abs(error) <= tol) {
            integral = 0;
            if (!isStill()) settledSince = 0;
            else if (settledSince == 0) settledSince = now;
            guarded(0,now,0);
            return;
        }
        settledSince = 0;
        // Override the normal PID cap for large moves, retaining direction and fault checks.
        if (Math.abs(error) > 100.0) {
            integral = 0;
            guarded(Math.copySign(1.0, error), now, 0);
            return;
        }
        if (i == 0 || !Double.isFinite(previous) || previous*error <= 0) integral = 0;
        double base = p*error - d*velocity;
        double candidate = integral + i*error*dt;
        double available = Math.max(0,limit-(error > 0 ? left : right));
        if (Math.abs(base+candidate) <= available || candidate*error < 0)
            integral = Math.max(-limit,Math.min(limit,candidate));
        double effort = base + integral;
        if (effort == 0 && p == 0 && i == 0 && d == 0) effort = error > 0 ? left : -right;
        else if (effort != 0) effort += effort > 0 ? left : -right;
        guarded(Math.max(-limit,Math.min(limit,effort)),now,0);
    }

    public void trackHomed(double radians) { update(true, Math.toDegrees(radians)); }
    public void idleHomed() { update(false,0); }

    private void update(boolean aim, double target) {
        long now = System.nanoTime();
        inHomedUpdate = true;
        try {
            updateHomed(aim,target,now);
        } finally {
            inHomedUpdate = false;
        }
    }

    private void updateHomed(boolean aim, double target, long now) {
        if (state == State.RECOVERING) {
            if (now < retryAt) return;
            if (homeActive()) {
                warning = "Waiting for home switch release before retry";
                return;
            }
            // Discard the old counter baseline only after leaving closed-loop aim.
            ticks = counter.getMotorCurrentPosition(ENCODER_PORT);
            previousAngle = searchStart = angle = velocity = dt = 0;
            lastSample = stillSince = 0;
            started = now;
            state = State.SEEKING_SLOW;
            slowRetry = true;
            warning = "Retrying home at slow speed";
        }
        if (!sample(now)) return;
        if (homed && retries > 0 && healthySince == 0) healthySince = now;
        if (healthySince != 0 && now-healthySince >= 3_000_000_000L) {
            retries = 0;
            warning = "";
            healthySince = 0;
        }
        if (checkRelease) {
            if (!homeActive()) checkRelease = false;
            else if (Math.abs(angle-edge) > 20) { recover("Home switch stuck active", now); return; }
        }
        if (homed) {
            if (aim) pid(target,now,true);
            else neutral();
            return;
        }
        if (!hasHomeSwitch()) { fail("Missing turretHome"); return; }
        if (state == State.DISABLED) {
            started = now;
            searchStart = previousAngle = angle;
            state = State.SEEKING;
        }
        if (state != State.RETURNING) {
            double travel = searchStart - angle;
            if (homeActive()) {
                if (slowRetry && travel < .5) {
                    recover("No encoder motion before home edge", now);
                    return;
                }
                slowRetry = false;
                // First active sample wins, even on startup. Keep travel since the
                // bracketed edge. The reed is offset from physical forward.
                double entry = (previousAngle + angle) * .5;
                angle += edge - entry;
                checkRelease = true;
                captureAngle = lowestAngle = angle;
                brakingHome = power * driveSign < 0 && velocity < 0;
                watchStart = settledSince = stillSince = 0;
                integral = 0;
                error = Double.NaN;
                started = now;
                state = State.RETURNING;
            } else {
                if (now-started > 10_000_000_000L || Math.abs(travel) > 380) {
                    recover("Home switch not found", now);
                    return;
                }
                if (travel >= 270) state = State.SEEKING_SLOW;
                double fast = HOME_POWER, slow = HOME_SLOW_POWER;
                if (!(fast > 0 && fast <= 1 && slow > 0 && slow <= .25)) {
                    fail("Check home powers");
                    return;
                }
                previousAngle = angle;
                guarded(state == State.SEEKING ? -fast : -Math.min(fast,slow),now,0);
                return;
            }
        }

        // Use the current request in the very same loop as the reed capture.
        // A moving goal may never settle, so gate feed separately on isAligned().
        if (!aim && now-started > 6_000_000_000L) { recover("Home return timeout", now); return; }
        pid(aim ? target : 0,now,true);
        if (state == State.FAULT || state == State.RECOVERING) return;
        if (aim || isAligned()) homed = true;
        else state = State.RETURNING;
    }

    // Only transfer a settled Auto or pre-match zero to the very next subsystem in this process.
    private static final AtomicReference<Home> saved = new AtomicReference<>();
    private final Home prior = saved.getAndSet(null);
    private static final class Home {
        final int count;
        final double angle, scale, edge;
        final boolean inverted;
        final long time;
        Home(TurretSubsystem t) {
            count = t.ticks;
            angle = t.angle;
            scale = t.scale;
            edge = t.edge;
            inverted = t.inverted;
            time = System.nanoTime();
        }
    }

    public static void clearSavedHome() { saved.set(null); }

    public void stopAuto() {
        saved.set(homed && isAligned() && Math.abs(Math.IEEEremainder(angle,360)) <= 3
                ? new Home(this) : null);
        stop();
    }

    public boolean resumeAutoHome() {
        if (prior == null || System.nanoTime()-prior.time > 120_000_000_000L
                || prior.scale != scale || prior.edge != edge || prior.inverted != inverted || !hasHomeSwitch() || homeActive()) return false;
        ticks = counter.getMotorCurrentPosition(ENCODER_PORT);
        double delta = (ticks-prior.count)*scale;
        if (Math.abs(delta) > 3) return false;
        angle = prior.angle + delta;
        homed = true;
        return true;
    }

    public boolean isHomed() { return homed && state != State.RECOVERING; }
    public String getWarning() { return warning; }
    public boolean isStill() { return stillSince != 0 && lastSample-stillSince >= 120_000_000L; }
    public boolean isAligned() {
        return state == State.TRACKING && settledSince != 0 && lastSample-settledSince >= 80_000_000L;
    }
    public double getHomeCoastDegrees() { return coastDegrees; }
    public int getTicks() { return ticks; }
    public double getAngleDegrees() { return angle; }
    public double getVelocity() { return velocity; }
    public double getErrorDegrees() { return error; }
    public double getPower() { return power; }
    public State getState() { return state; }
    public String getFault() { return fault; }
}
