package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

import java.io.*;
import static java.lang.Math.*;
import static org.firstinspires.ftc.teamcode.subsystems.TurretCalibration.*;

@Configurable
@TeleOp(name="Turret Tracking Test", group="Test")
public class TurretTrackingTest extends OpMode {
    public static volatile double SCORE_DEG = 3, FINE_DEG = 1;
    // Snapshot at X press. Start with pure PD, optional directional friction compensation.
    public static volatile double KP = .012, KD = .00015;
    public static volatile double LEFT_KS = 0, RIGHT_KS = 0, POWER_LIMIT = .10;
    private static final int[] RATES = {30,60,90,120,180};
    private static final int[] CROSSING_RATES = {60,120};
    private TurretSubsystem turret;
    private VoltageSensor battery;
    private BufferedWriter csv;
    private File file;
    private boolean running, lastX, lastA, lastB;
    private int run, sign;
    private long start, stillSince;
    private int rejected, crossings;
    private double previousV, previousAngle, previousSpeed, previousTime, innovation, loopMs;
    private boolean crossed;
    private final Stats baseline = new Stats(), crossing = new Stats();

    // Count time with missing feedback separately. Keep the two protocols comparable.
    static final class Stats {
        double total, valid, inside, squared, worst;
        void reset() { total = valid = inside = squared = worst = 0; }
        void add(double dt, double error, double score) {
            total += dt;
            if (!Double.isFinite(error)) return;
            valid += dt;
            if (abs(error) <= score) inside += dt;
            squared += dt*error*error;
            worst = max(worst,abs(error));
        }
    }
    private double origin, elapsed;
    private String status = "Face forward. Tap A to save zero if needed.";
    private Controller control;
    private final Goal goal = new Goal();

    // Each block travels 0 -> +45 -> -45 -> 0 then holds. Then sine and dedicated CW wrap sweeps.
    static final class Goal {
        String phase;
        double angle, rate;
        boolean at(double t) {
            angle = rate = 0;
            phase = "REST";
            t -= .5;
            if (t < 0) return true;
            for (int v : RATES) {
                double leg = 45.0/v;
                if (t < 4*leg) {
                    phase = "SWEEP_" + v;
                    rate = t < leg || t >= 3*leg ? v : -v;
                    angle = t < leg ? v*t : t < 3*leg ? 90-v*t : v*t-180;
                    return true;
                }
                t -= 4*leg;
                if (t < 1.5) { phase = "STOP_" + v; return true; }
                t -= 1.5;
            }
            if (t < 6) {
                phase = "SINE";
                double w = 2*PI/3;
                angle = 45*sin(w*t);
                rate = 45*w*cos(w*t);
                return true;
            }
            t -= 6;
            if (t < 2) { phase = "HOLD"; return true; }
            t -= 2;
            // Start from the same origin. The measured wrap was ~48 deg CW from forward.
            for (int v : CROSSING_RATES) {
                double leg = 65.0/v;
                phase = "CROSS_" + v;
                if (t < 2*leg) {
                    rate = t < leg ? -v : v;
                    angle = t < leg ? -v*t : v*t-130;
                    return true;
                }
                t -= 2*leg;
                if (t < 1.5) { phase = "CROSS_STOP_" + v; return true; }
                t -= 1.5;
            }
            phase = "FINAL";
            return false;
        }
    }

    // Independent of the generator. Accept a new bearing and angular rate on every sample.
    static final class Controller implements TurretSubsystem.TrackingTestController {
        final double kp = KP, kd = KD, left = LEFT_KS, right = RIGHT_KS;
        final double cap = min(.10, min(MAX_POWER, POWER_LIMIT)), fine = FINE_DEG, score = SCORE_DEG;
        double target, rate, error, pTerm, dTerm;

        boolean valid() {
            return kp > 0 && kd >= 0 && Double.isFinite(kp + kd)
                    && left >= 0 && right >= 0 && cap > 0 && left <= cap && right <= cap
                    && fine > 0 && fine <= score && score <= 10;
        }

        @Override public double command(double angle, double speed, double dt) {
            error = IEEEremainder(target-angle,360);
            // Derivative on measured velocity avoids a kick when the target changes.
            pTerm = kp * error;
            dTerm = -kd * speed;
            if (abs(error) <= fine) return 0;
            double effort = pTerm + dTerm;
            if (effort != 0) effort += effort > 0 ? left : -right;
            return max(-cap,min(cap,effort));
        }
    }

    @Override public void init() {
        turret = new TurretSubsystem(hardwareMap);
        for (VoltageSensor sensor : hardwareMap.voltageSensor) { battery = sensor; break; }
        try {
            File dir = new File(AppUtil.FIRST_FOLDER,"turret-logs");
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create log directory");
            file = File.createTempFile("tracking-"+System.currentTimeMillis()+"-", ".csv",dir);
            csv = new BufferedWriter(new FileWriter(file));
            csv.write("run,time_s,phase,target_deg,target_dps,actual_deg,filtered_dps,error_deg,predicted_deg,demand_dps,power,trims,raw_v,rejected,battery_v,score_deg,fine_deg,lead_s,coast_s,gain,accel,left_ks,right_ks,cap,loop_ms,accepted_v,zero_v,raw_dps,innovation_deg,wrap_crossing,reject_count,encoder_sign,servo_sign,controller,kp,kd,p_term,d_term,event\n");
            csv.flush();
        } catch (IOException e) { failed(e); }
    }

    private void failed(IOException e) {
        turret.stop();
        running = false;
        status = "CSV error " + e.getMessage();
        close();
    }

    private void close() {
        try { if (csv != null) csv.close(); }
        catch (IOException e) { status = e.toString(); }
        csv = null;
    }

    private void measure(double dt) {
        loopMs = dt*1000;
        crossed = false;
        innovation = Double.NaN;
        if (turret.isSampleRejected()) {
            rejected++;
            control.error = control.pTerm = control.dTerm = Double.NaN;
        } else {
            double volts = turret.getSampledVoltage();
            crossed = abs(volts-previousV) > ENCODER_SPAN_VOLTS/2;
            if (crossed) crossings++;
            // Compare unwrapped travel to the prediction from the last accepted sample.
            innovation = turret.getAngleDegrees()-previousAngle-previousSpeed*(elapsed-previousTime);
            previousTime = elapsed;
            previousAngle = turret.getAngleDegrees();
            previousSpeed = turret.getFilteredSpeed();
            previousV = volts;
        }
        if (goal.rate != 0) {
            Stats stats = goal.phase.startsWith("CROSS_") ? crossing : baseline;
            stats.add(dt,control.error,control.score);
        }
    }

    private void show(String label, Stats stats) {
        if (stats.valid > 0) telemetry.addData(label,"%.1f%% <= %.1f deg, RMS %.2f, max %.2f, lost %.0f ms",
                100*stats.inside/stats.valid,control.score,sqrt(stats.squared/stats.valid),
                stats.worst,1000*(stats.total-stats.valid));
    }

    private void record(String event) throws IOException {
        // Retain legacy prediction and motion-profile columns as NaN for older log readers.
        Controller c = control;
        csv.write(run+","+elapsed+","+goal.phase+","+c.target+","+c.rate+","+turret.getAngleDegrees()
                +","+turret.getFilteredSpeed()+","+c.error+",NaN,NaN"+","+turret.getPower()
                +",0"+","+turret.getRawSampleVolts()+","+turret.isSampleRejected()
                +","+(battery == null ? Double.NaN : battery.getVoltage())+","+c.score+","+c.fine
                +",NaN,NaN,NaN,NaN"+","+c.left+","+c.right+","+c.cap+","+loopMs
                +","+turret.getSampledVoltage()+","+turret.getZero()+","+turret.getVelocityDegSec()
                +","+innovation+","+crossed+","+rejected+","+ENCODER_SIGN+","+sign+",PD,"+c.kp+","+c.kd+","+c.pTerm+","+c.dTerm+","+event+"\n");
    }

    private void finish(String message) throws IOException {
        turret.stop();
        running = false;
        status = message;
        crossed = false;
        innovation = loopMs = Double.NaN;
        record(message);
        csv.flush();
    }

    @Override public void loop() {
        boolean x = gamepad1.x, a = gamepad1.a, b = gamepad1.b;
        long now = System.nanoTime();
        try {
            if (running && (!x || b)) finish("ABORT");
            else if (!running && csv != null) {
                if (turret.getState() == TurretSubsystem.State.FAULT) {
                    turret.observeTestFault(!x && b && !lastB);
                    status = turret.getState() == TurretSubsystem.State.FAULT
                            ? "Face forward then tap B with X released" : "Ready";
                } else {
                    if (!x && a && !lastA) status = turret.saveForward() ? "Forward saved" : "Invalid zero";
                    turret.observe();
                    if (!Double.isFinite(turret.getAngleDegrees()) || turret.isSampleRejected()
                            || abs(turret.getFilteredSpeed()) >= 5 || a) stillSince = 0;
                    else if (stillSince == 0) stillSince = now;
                    if (x && !lastX && !b) {
                        Controller next = new Controller();
                        origin = turret.getAngleDegrees();
                        if (!next.valid()) status = "Check Panels settings";
                        else if (!(abs(origin) <= 10) || turret.isSampleRejected()
                                || stillSince == 0 || now-stillSince < 200_000_000L) status = "Release X. Hold still near forward for 0.2 s.";
                        else {
                            control = next;
                            sign = SERVO_SIGN;
                            start = now;
                            stillSince = 0;
                            elapsed = previousTime = 0;
                            previousV = turret.getSampledVoltage();
                            previousAngle = origin;
                            previousSpeed = turret.getFilteredSpeed();
                            crossings = rejected = 0;
                            baseline.reset();
                            crossing.reset();
                            running = true;
                            run++;
                        }
                    }
                }
            }
            if (running) {
                double dt = (now-start)*1e-9-elapsed;
                elapsed += dt;
                if (!goal.at(elapsed)) finish("DONE");
                else if (sign != SERVO_SIGN || !(MAX_POWER >= control.cap)) finish("CONFIG_CHANGED");
                else {
                    status = goal.phase;
                    control.target = origin+goal.angle;
                    control.rate = goal.rate;
                    turret.characterizeTracking(control);
                    if (turret.getState() == TurretSubsystem.State.FAULT) {
                        control.error = control.pTerm = control.dTerm = Double.NaN;
                        finish("FAULT");
                    }
                    else if (abs(turret.getAngleDegrees()-origin) > 80) finish("TRAVEL_LIMIT");
                    else {
                        measure(dt);
                        record("");
                    }
                }
            }
        } catch (IOException e) { failed(e); }
        lastX=x; lastA=a; lastB=b;
        telemetry.addLine("Face forward. A saves. Hold X to run. Release or B stops.");
        telemetry.addData("PD test",status);
        telemetry.addData("State",turret.getState()+" "+turret.getFault()+" "+turret.getMotionWarning());
        telemetry.addData("Angle / power","%.2f / %.3f",turret.getAngleDegrees(),turret.getPower());
        if (running) telemetry.addData("Target / error","%.2f / %.2f",control.target,control.error);
        show("Moving",baseline);
        show("Cross sweeps",crossing);
        telemetry.addData("Wrap crossings / rejected","%d / %d",crossings,rejected);
        if (file != null) telemetry.addData("CSV",file.getName());
    }

    @Override public void stop() {
        turret.stop();
        close();
    }
}
