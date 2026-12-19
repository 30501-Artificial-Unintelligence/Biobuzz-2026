package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

import static org.firstinspires.ftc.teamcode.subsystems.TurretCalibration.*;
import static org.firstinspires.ftc.teamcode.testingTeleOps.AbsEncoderTestTeleOp.*;

/** Hold X for one automatic sequence. No movement in init or while selecting a test. */
@Configurable
@TeleOp(name = "Turret Characterization Test", group = "Test")
public class TurretCharacterizationTest extends OpMode {
    private enum Mode { FRICTION, VELOCITY, STEP, PULSE, NO_TRIM }
    private enum Phase { REST, UP, DOWN, RUN, COAST, ZERO, STEP, RETURN }
    // Only ZERO/RETURN may park slightly off center. STEP always uses the measured origin.
    private static final double PARK_TOLERANCE_DEG = 2.0;
    // Keep starts local to forward, without requiring the servos to overcome stiction.
    private static final double BASELINE_WINDOW_DEG = 10;
    private boolean measuringBaseline;
    private static final int[] POWERS = {50, 60, 70, 80, 100, 120, 150, 200}; // thousandths
    private static final int[] ANGLES = {5, 10, 30, 45, 60, 90, 135, 180};
    private static final int[] PULSE_MS = {40, 50, 60, 70, 80, 90, 100, 120};
    private static final int PULSE_REPS = 5;
    private long pulseStart;
    private double appliedMs;
    private int pulseMs() { return PULSE_MS[index / (2 * PULSE_REPS)]; }
    private Mode mode = Mode.FRICTION;
    private Phase phase;
    private TurretSubsystem turret;
    private VoltageSensor battery;
    private BufferedWriter csv;
    private File file;
    private boolean running, wasX, wasA, wasB, wasLeft, wasRight, wasY, profile, adaptive;
    private int index, attempt, level, signAtStart;
    private long startNs, phaseNs, stableNs;
    private double zero, stepOrigin, phaseAngle, restAngle, peak, speed, volts, midAngle;
    private double vmax, accel, kp, kd, kv, leftKs, rightKs, profileLimit, tolerance, trimMs, trimDeg;
    private String status = "Face forward. A saves zero if needed.";
    private String result = "";

    @Override public void init() {
        turret = new TurretSubsystem(hardwareMap);
        for (VoltageSensor v : hardwareMap.voltageSensor) { battery = v; break; }
        try {
            File dir = new File(AppUtil.FIRST_FOLDER, "turret-logs");
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create " + dir);
            file = File.createTempFile("turret-" + System.currentTimeMillis() + "-", ".csv", dir);
            csv = new BufferedWriter(new FileWriter(file));
            csv.write("time_ms,attempt,mode,trial,rep,direction,phase,phase_ms,target_deg,actual_deg,"
                    + "velocity_deg_s,power,voltage,error_deg,encoder_v,zero_v,request,profile,"
                    + "reference_deg,reference_deg_s,kp,ki,kd,kv,ks_left,ks_right,max_power,"
                    + "max_deg_s,accel_deg_s2,servo_sign,encoder_sign,tolerance_deg,raw_v,rejected,reject_count,filtered_deg_s,trim_count,trim_ms,trim_deg,pulse_ms,applied_ms,adaptive_trim,trim_requested_ms,trim_applied_ms,trim_active,coast_ms,predicted_travel_deg,event\n");
            csv.flush();
        } catch (IOException e) { logError(e); }
        telemetry.addLine(status);
    }

    private boolean stepMode() { return mode == Mode.STEP || mode == Mode.NO_TRIM; }

    // Initial coast estimates from the 0.10 velocity runs. Snapshot for a full sequence.
    public static volatile double LEFT_COAST_MS = 112, RIGHT_COAST_MS = 105;
    public static volatile double LEFT_5_MS = 90, RIGHT_5_MS = 90;
    public static volatile double LEFT_10_MS = 128, RIGHT_10_MS = 128;
    private final double[] errors = new double[ANGLES.length*6];
    private double leftCoast, rightCoast, left5, right5, left10, right10;
    private final SingleDrive drive = new SingleDrive();

    // Once neutral, never reapply power until the next phase. Angles are unwrapped
    // so +180 and -180 exercise the requested sides even at the branch cut.
    private final class SingleDrive implements TurretSubsystem.TrackingTestController {
        double distance, dir, seconds, prediction, filtered, duration;
        boolean cut;
        void begin(double delta) {
            dir = Math.signum(delta);
            distance = Math.abs(delta);
            seconds = prediction = filtered = 0;
            cut = distance <= 1;
            double five = dir > 0 ? left5 : right5;
            double ten = dir > 0 ? left10 : right10;
            duration = distance <= 5 ? five * Math.sqrt(distance/5)
                    : five + (ten-five)*(distance-5)/5;
        }
        @Override public double command(double angle, double speed, double dt) {
            if (cut) return 0;
            if (pulseStart == 0) pulseStart = System.nanoTime();
            seconds = (System.nanoTime()-pulseStart)*1e-9;
            double moved = (angle-phaseAngle)*dir;
            // Smooth hub sample quantization. Include some acceleration during the
            // velocity filter delay, tapering the allowance at cruising speed.
            filtered += dt/(.025+dt)*(dir*speed-filtered);
            double cruise = dir > 0 ? 302 : 278;
            double v = Math.max(0, Math.min(cruise, filtered));
            double coast = (dir > 0 ? leftCoast : rightCoast)*.001;
            prediction = moved + coast*(v + 75*Math.min(1,seconds/.16)*(1-v/cruise));
            boolean small = distance <= 12;
            if (moved >= distance || (small ? seconds*1000 >= duration : prediction >= distance)) {
                cut = true;
                appliedMs = seconds*1000;
                return 0;
            }
            return dir*(small ? (dir > 0 ? leftKs : rightKs) : .10);
        }
    }

    private void score(double residual) {
        errors[index] = residual;
        double[] sorted = java.util.Arrays.copyOf(errors,index+1);
        java.util.Arrays.sort(sorted);
        double median = (sorted[index/2]+sorted[(index+1)/2])/2;
        result = String.format(java.util.Locale.US, "%d/48 median %.2f / worst %.2f deg %s",
                index+1,median,sorted[index],index+1 < count() ? "" :
                        (median <= 3 && sorted[index] <= 4 ? "PASS" : "FAIL"));
    }

    private int count() {
        if (mode == Mode.PULSE) return PULSE_MS.length * 2 * PULSE_REPS;
        return mode == Mode.FRICTION ? 10 : mode == Mode.VELOCITY ? POWERS.length*2 : ANGLES.length*6; }
    private int direction() { return index % 2 == 0 ? 1 : -1; }
    private int rep() {
        if (mode == Mode.PULSE) return index / 2 % PULSE_REPS + 1;
        return stepMode() ? index/2%3 + 1 : mode == Mode.FRICTION ? index/2 + 1 : 1; }
    private double request() {
        if (mode == Mode.PULSE) return direction() > 0 ? leftKs : -rightKs;
        if (stepMode()) return direction() * ANGLES[index/6];
        return direction() * (mode == Mode.VELOCITY ? POWERS[index/2] : level) / 1000.0;
    }

    @Override public void loop() {
        boolean x = gamepad1.x, a = gamepad1.a, b = gamepad1.b, y = gamepad1.y;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        long now = System.nanoTime();
        try {
            if (running && (!x || b)) finish("ABORT");
            else if (!running) {
                if (turret.getState() == TurretSubsystem.State.FAULT) {
                    turret.observeTestFault(!x && b && !wasB);
                    status = "Check fault. Face forward and tap B with X released.";
                } else {
                    if (!x && a && !wasA) status = turret.saveForward() ? "Forward saved" : "Invalid zero";
                    turret.observe();
                    if (!x && ((right && !wasRight) || (left && !wasLeft))) {
                        Mode[] modes = Mode.values();
                        mode = modes[(mode.ordinal() + (right ? 1 : modes.length - 1)) % modes.length];
                        result = "";
                        index = 0;
                        status = "Ready";
                    }
                    if (!x && y && !wasY) { index = 0; result = ""; status = "Sequence reset"; }
                    if (x && !wasX && !b) begin(now);
                }
            }
            if (running) tick(now);
        } catch (IOException e) { logError(e); }
        wasX=x; wasA=a; wasB=b; wasLeft=left; wasRight=right; wasY=y;
        telemetry.addData("Test / trial", "%s %d/%d", mode, Math.min(index+1,count()), count());
        telemetry.addLine("D-pad L/R selects. Hold X to run. Release or B stops. Y resets sequence.");
        telemetry.addLine(mode == Mode.NO_TRIM ? "Single drive. Median <=3, worst <=4 deg. Clear full rotation."
                : mode == Mode.PULSE ? "Open-loop kS pulses. Clear full rotation."
                : stepMode() ? "Relative steps. Wait for a still baseline near forward."
                : "Open loop, independent of MAX_POWER. Up to 0.20. Clear full rotation.");
        telemetry.addLine(status);
        if (running && measuringBaseline) telemetry.addLine("Neutral: measuring stationary baseline");
        if (running && mode == Mode.PULSE) {
            telemetry.addData("Phase / ms / power", "%s / %d / %.3f", phase, pulseMs(), request());
        } else if (running && stepMode()) {
            telemetry.addData("Phase / target deg", "%s / %.2f", phase,
                    phase == Phase.STEP ? stepOrigin + request() : zero);
        } else if (running) telemetry.addData("Phase / request", "%s / %.3f", phase, request());
        telemetry.addData("Angle / deg/s / power", "%.2f / %.1f / %.3f", turret.getAngleDegrees(), speed, turret.getPower());
        telemetry.addData("State", "%s %s", turret.getState(), turret.getFault());
        if (!result.isEmpty()) telemetry.addLine(result);
        telemetry.addData("Rejected samples / trims", "%d / %d", turret.getRejectedSamples(),
                profile ? turret.getTrimCount() : 0);
        if (running && adaptive) {
            telemetry.addData("Adaptive trim requested / applied ms", "%d / %.1f",
                    turret.getTrimRequestedMs(), turret.getTrimAppliedMs());
        }
        telemetry.addData("CSV", csv == null ? "LOG UNAVAILABLE" : file.getName());
    }

    private void begin(long now) {
        if (csv == null) { status = "No CSV. Check storage."; return; }
        if (index >= count()) { status = "Complete. Release X, tap Y to repeat."; return; }
        if (!Double.isFinite(turret.getAngleDegrees())) { status = "Release X and face forward. A saves zero."; return; }
        if (attempt == 0) startNs = now;
        profile = mode == Mode.STEP && USE_PROFILE;
        adaptive = profile && PROFILE_ADAPTIVE_TRIM;
        turret.setAdaptiveTrim(adaptive);
        vmax = PROFILE_MAX_DEG_S; accel = PROFILE_ACCEL_DEG_S2;
        kp = PROFILE_KP; kd = PROFILE_KD; kv = PROFILE_KV;
        leftKs = PROFILE_KS_LEFT; rightKs = PROFILE_KS_RIGHT;
        profileLimit = PROFILE_MAX_POWER; tolerance = PROFILE_TOLERANCE_DEG;
        if (mode == Mode.NO_TRIM) {
            if (index == 0) {
                leftCoast = LEFT_COAST_MS; rightCoast = RIGHT_COAST_MS;
                left5 = LEFT_5_MS; right5 = RIGHT_5_MS;
                left10 = LEFT_10_MS; right10 = RIGHT_10_MS;
            }
            if (!(leftCoast >= 50 && leftCoast <= 200 && rightCoast >= 50 && rightCoast <= 200
                    && left5 > 0 && left5 <= left10 && left10 <= 180
                    && right5 > 0 && right5 <= right10 && right10 <= 180
                    && profileLimit >= .10 && MAX_POWER >= .10)) {
                status = "Check coast, short durations and power limits (need 0.10)";
                return;
            }
        }
        if ((mode == Mode.PULSE || mode == Mode.NO_TRIM) && !(leftKs > 0 && leftKs <= 0.10 && rightKs > 0 && rightKs <= 0.10)) {
            status = "Test requires both PROFILE_KS values in (0, 0.10].";
            return;
        }
        trimMs = PROFILE_TRIM_MS; trimDeg = PROFILE_TRIM_DEG;
        if (mode == Mode.NO_TRIM) {
            vmax = accel = Double.NaN;
            if (index == 0) result = "";
        }
        signAtStart = SERVO_SIGN;
        zero = 360 * Math.rint(turret.getAngleDegrees()/360);
        running = true;
        status = "Running. Release X to stop.";
        speed = 0;
        nextTrial(now);
    }

    private void nextTrial(long now) {
        pulseStart = 0;
        appliedMs = Double.NaN;
        attempt++;
        level = 20;
        restAngle = turret.getAngleDegrees();
        change(stepMode() ? Phase.ZERO : Phase.REST, now);
    }

    private void change(Phase next, long now) {
        phase = next;
        phaseNs = now;
        phaseAngle = turret.getAngleDegrees();
        measuringBaseline = next == Phase.ZERO && Math.abs(phaseAngle-zero) <= BASELINE_WINDOW_DEG;
        if (next == Phase.STEP) stepOrigin = phaseAngle;
        if (mode == Mode.NO_TRIM) {
            pulseStart = 0;
            appliedMs = Double.NaN;
            drive.begin(next == Phase.STEP ? request() : zero-phaseAngle);
        }
        if (profile) {
            turret.setProfileTuning(leftKs, rightKs, profileLimit,
                    next == Phase.STEP ? tolerance : PARK_TOLERANCE_DEG, trimMs, trimDeg);
        }
        midAngle = Double.NaN;
        stableNs = 0;
        peak = 0;
    }

    private void tick(long now) throws IOException {
        if (SERVO_SIGN != signAtStart) { finish("SIGN_CHANGED"); return; }
        double target = Double.NaN;
        if (stepMode()) {
            target = phase == Phase.STEP ? stepOrigin + request() : zero;
            if (measuringBaseline) turret.characterizePower(0);
            else if (mode == Mode.NO_TRIM) {
                if (!(MAX_POWER >= .10 && PROFILE_MAX_POWER >= .10)) { finish("LIMIT_CHANGED"); return; }
                turret.characterizeTracking(drive);
                if (turret.isSampleRejected() && !drive.cut && turret.getState() != TurretSubsystem.State.FAULT) { finish("INTERRUPTED_SAMPLE"); return; }
            }
            else turret.characterizeStep(target, profile, vmax, accel, kp, kd, kv);
        } else if (mode == Mode.PULSE && phase == Phase.RUN) {
            // Timestamp the software command edges. Physical PWM timing may differ.
            boolean end = pulseStart != 0 && now - pulseStart >= pulseMs() * 1_000_000L;
            turret.characterizePower(end ? 0 : request());
            long edge = System.nanoTime();
            if (turret.isSampleRejected() && turret.getState() != TurretSubsystem.State.FAULT) {
                // An ignored sample can defer a power change. Never leave a pulse running.
                finish("PULSE_SAMPLE_REJECTED");
                return;
            }
            if (end) {
                appliedMs = (edge - pulseStart) * 1e-6;
                change(Phase.COAST, now);
            } else if (pulseStart == 0) {
                pulseStart = edge;
                restAngle = turret.getAngleDegrees();
                phaseNs = now;
            }
        } else {
            turret.characterizePower(phase == Phase.REST || phase == Phase.COAST ? 0 : request());
        }
        double angle = turret.getAngleDegrees();
        volts = battery == null ? Double.NaN : battery.getVoltage();
        if (turret.isSampleRejected() && turret.getState() != TurretSubsystem.State.FAULT) {
            stableNs = 0;
            write(now, target, "REJECTED_SAMPLE");
            return;
        }
        if (turret.getState() != TurretSubsystem.State.TRACKING || !Double.isFinite(angle)) {
            finish("SENSOR_OR_CONFIG_FAULT");
            return;
        }
        speed = turret.getFilteredSpeed();
        double elapsed = (now-phaseNs)*1e-9;
        double travel = (angle-phaseAngle)*direction();
        double residual = Math.abs(target-angle);
        boolean stationary = Math.abs(speed)<5;
        double allowed = phase == Phase.STEP ? (profile ? tolerance : 1) : PARK_TOLERANCE_DEG;
        boolean referenceDone = !profile || turret.getReferenceDegrees() == target;
        boolean settled = stationary && (!stepMode() || (measuringBaseline
                ? residual <= BASELINE_WINDOW_DEG : residual <= allowed && referenceDone));
        if (mode == Mode.NO_TRIM) {
            settled = stationary && (measuringBaseline || drive.cut)
                    && (phase == Phase.STEP || residual <= BASELINE_WINDOW_DEG);
            if (!drive.cut && !measuringBaseline && (elapsed > 1.8
                    || (elapsed > .45 && (angle-phaseAngle)*drive.dir < .5)
                    || (angle-phaseAngle)*drive.dir < -5)) {
                finish("DRIVE_FAILED");
                return;
            }
        }
        if (!settled) stableNs = 0;
        else if (stableNs == 0) stableNs = now;
        double stable = stableNs == 0 ? 0 : (now-stableNs)*1e-9;
        write(now, target, "");
        if (!stepMode() && (angle-restAngle)*direction() < -5) { finish("REVERSED"); return; }
        if (mode == Mode.PULSE && Math.abs(angle-restAngle) > 60) { finish("EXCESS_TRAVEL"); return; }
        if (stepMode() && Math.abs(angle-zero)>220) { finish("EXCESS_TRAVEL"); return; }
        switch (phase) {
            case REST:
                if (stable >= .4) {
                    restAngle = angle;
                    change(mode == Mode.FRICTION ? Phase.UP : Phase.RUN, now);
                } else if (elapsed > 2) finish("NOT_STILL");
                break;
            case UP:
            case DOWN:
                if (elapsed >= .15 && Double.isNaN(midAngle)) midAngle = angle;
                if (elapsed < .300) break;
                // Discount coast from the preceding level on the downward ramp.
                boolean moved = phase == Phase.UP ? travel >= 0.8 : (angle-midAngle)*direction() >= 0.4;
                if (phase == Phase.UP && !moved) {
                    if (level >= 200) { finish("NO_BREAKAWAY"); return; }
                    level += 5;
                    change(Phase.UP, now);
                } else if (phase == Phase.UP) {
                    result = "Breakaway " + request();
                    change(Phase.DOWN, now); // confirm at same power before stepping down
                } else if (!moved || level == 0) {
                    result += " / first slow step " + request();
                    change(Phase.COAST, now);
                } else {
                    level -= 5;
                    change(Phase.DOWN, now);
                }
                break;
            case RUN:
                if (mode == Mode.VELOCITY && elapsed >= 1.25) change(Phase.COAST, now);
                break;
            case COAST:
                if (elapsed >= .65 && stable >= .3) {
                    if (mode == Mode.PULSE) {
                        result = pulseMs() + " ms (" + Math.round(appliedMs) + " actual cmd), delta "
                                + Math.round((angle-restAngle)*100)/100.0 + " deg";
                    }
                    complete(now);
                }
                else if (elapsed > 2.5) finish("STILL_MOVING");
                break;
            case ZERO:
            case RETURN:
                // Still command a real return. If it stalls near zero, switch to neutral
                // and measure a stationary baseline before accepting an offset.
                if (mode != Mode.NO_TRIM && !measuringBaseline && referenceDone && stationary && elapsed >= 1.5
                        && residual > PARK_TOLERANCE_DEG && residual <= BASELINE_WINDOW_DEG) {
                    measuringBaseline = true;
                    stableNs = 0;
                    turret.stop();
                    break;
                }
                if (stable >= .35) {
                    write(now, target, phase == Phase.ZERO ? "BASELINE" : "RETURN_END");
                    if (phase == Phase.ZERO) {
                        turret.stop();
                        change(Phase.STEP, now);
                    } else complete(now);
                } else if (elapsed > 6) finish(phase == Phase.ZERO ? "ZERO_TIMEOUT" : "RETURN_TIMEOUT");
                break;
            case STEP:
                peak = Math.max(peak, (angle-target)*direction());
                if (mode == Mode.NO_TRIM) {
                    // Score the first stationary endpoint independently of its size.
                    if (stable >= .45) {
                        score(residual);
                        write(now,target,"FIRST_STOP");
                        turret.stop();
                        change(Phase.RETURN,now);
                    } else if (elapsed >= 4) finish("NOT_STILL");
                    break;
                }
                if (stable >= .45 || elapsed >= 6) {
                    result = "Peak overshoot " + Math.round(peak*10)/10.0 + " deg"
                            + (stable >= .45 ? "" : " (timeout)");
                    write(now, target, stable >= .45 ? "SETTLED" : "TIMEOUT");
                    turret.stop();
                    change(Phase.RETURN, now);
                }
                break;
        }
    }

    private void complete(long now) throws IOException {
        turret.stop();
        write(now, stepMode() ? zero : Double.NaN, "COMPLETE");
        csv.flush();
        if (++index >= count()) { running = false; status = "Complete. Y repeats."; }
        else nextTrial(now);
    }

    private void write(long now, double target, String event) throws IOException {
        double angle = turret.getAngleDegrees();
        boolean single = mode == Mode.NO_TRIM;
        csv.write((now-startNs)/1e6 + "," + attempt + "," + mode + "," + (index+1) + "," + rep()
                + "," + direction() + "," + phase + "," + (now-phaseNs)/1e6 + "," + target + "," + angle
                + "," + turret.getVelocityDegSec() + "," + turret.getPower() + "," + volts + "," + (target-angle)
                + "," + turret.getSampledVoltage() + "," + turret.getZero() + "," + request() + "," + profile
                + "," + (measuringBaseline ? Double.NaN : profile ? turret.getReferenceDegrees() : target)
                + "," + (profile && !measuringBaseline ? turret.getReferenceSpeed() : Double.NaN)
                + "," + (single ? 0 : profile ? kp : kP) + "," + (single || profile ? 0 : kI) + "," + (single ? 0 : profile ? kd : kD)
                + "," + (profile ? kv : 0) + "," + (single || profile || mode == Mode.PULSE ? leftKs : kS_LEFT) + "," + (single || profile || mode == Mode.PULSE ? rightKs : kS_RIGHT)
                + "," + (single ? .10 : profile ? Math.min(profileLimit, MAX_POWER) : MAX_POWER)
                + "," + vmax + "," + accel + "," + SERVO_SIGN + "," + ENCODER_SIGN
                + "," + (single ? 4 : profile ? (phase == Phase.STEP ? tolerance : PARK_TOLERANCE_DEG) : TOLERANCE_DEG) + "," + turret.getRawSampleVolts()
                + "," + turret.isSampleRejected() + "," + turret.getRejectedSamples()
                + "," + turret.getFilteredSpeed() + "," + (profile ? turret.getTrimCount() : 0)
                + "," + (single ? 0 : adaptive ? turret.getTrimRequestedMs() : trimMs) + "," + (single ? 0 : trimDeg) + "," + (mode == Mode.PULSE ? pulseMs() : single && drive.distance <= 12 ? Math.round(drive.duration) : 0)
                + "," + appliedMs + "," + adaptive + "," + (adaptive ? turret.getTrimRequestedMs() : 0)
                + "," + (adaptive ? turret.getTrimAppliedMs() : Double.NaN)
                + "," + (adaptive && turret.isTrimActive()) + "," + (single ? (drive.dir > 0 ? leftCoast : rightCoast) : Double.NaN)
                + "," + (single ? drive.prediction : Double.NaN) + "," + event + "\n");
    }

    private void finish(String event) throws IOException {
        turret.stop();
        running = false;
        status = event + ". Release X, then hold X to retry trial.";
        write(System.nanoTime(), Double.NaN, event);
        csv.flush();
    }

    private void logError(IOException e) {
        turret.stop();
        running = false;
        status = "CSV error: " + e.getMessage();
        if (csv != null) try { csv.close(); } catch (IOException ignored) { }
        csv = null;
    }

    @Override public void stop() {
        try {
            if (running) finish("STOP");
            else turret.stop();
            if (csv != null) csv.close();
        } catch (IOException e) { logError(e); }
    }
}

