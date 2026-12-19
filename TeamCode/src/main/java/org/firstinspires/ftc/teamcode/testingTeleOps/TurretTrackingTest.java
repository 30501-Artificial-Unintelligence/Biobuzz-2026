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
    public static volatile double LEAD_MS = 100, COAST_MS = 100;
    public static volatile double POSITION_GAIN = 7, ACCEL_DPS2 = 1200;
    public static volatile double LEFT_KS = .065, RIGHT_KS = .075, POWER_LIMIT = .10;
    private static final int[] RATES = {30,60,90,120,180};
    private TurretSubsystem turret;
    private VoltageSensor battery;
    private BufferedWriter csv;
    private File file;
    private boolean running, lastX, lastA, lastB;
    private int run, sign;
    private long start;
    private double origin, elapsed, moving, inside, squared;
    private String status = "Face forward. Tap A to save zero if needed.";
    private Controller control;
    private final Goal goal = new Goal();

    // Each block travels 0 -> +45 -> -45 -> 0 then holds. Finish with two sine cycles.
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
            phase = "FINAL";
            return t < 8;
        }
    }

    // Independent of the generator. Accept a new bearing and angular rate on every sample.
    static final class Controller implements TurretSubsystem.TrackingTestController {
        final double lead = LEAD_MS*.001, coast = COAST_MS*.001, gain = POSITION_GAIN;
        final double accel = ACCEL_DPS2, left = LEFT_KS, right = RIGHT_KS;
        final double cap = min(.10, min(MAX_POWER, POWER_LIMIT)), fine = FINE_DEG, score = SCORE_DEG;
        double target, rate, error, predicted, demand, pulse, pulseTime, quiet, rest;
        int trims;
        boolean valid() {
            return lead >= 0 && lead <= .25 && coast >= 0 && coast <= .25
                    && gain > 0 && gain <= 30 && accel > 0 && accel <= 10000
                    && left > 0 && right > 0 && left <= cap && right <= cap
                    && fine > 0 && fine <= score && score <= 10;
        }

        @Override public double command(double angle, double speed, double dt) {
            error = IEEEremainder(target-angle,360);
            predicted = error + lead*rate - coast*speed;
            if (abs(rate) > .01) {
                pulse = pulseTime = quiet = rest = 0;
                trims = 0;
            } else {
                quiet = max(0,quiet-dt);
                rest = abs(speed) < 5 ? rest+dt : 0;
                if (abs(error) <= fine) {
                    pulse = demand = 0;
                    return 0;
                }
                if (pulse != 0) {
                    pulseTime -= dt;
                    if (pulseTime > 0 && pulse*error > 0) return pulse;
                    pulse = rest = 0;
                    quiet = .30;
                }
                if (abs(error) <= 7 || quiet > 0) {
                    demand = 0;
                    if (rest < .12 || quiet > 0 || trims >= 3) return 0;
                    // In STEP, CW 70/80/90 ms moved only ~2/2.5/3.4 degrees.
                    double e = abs(error);
                    pulseTime = error > 0 ? (e<=2?.050:e<=3?.065:e<=4?.080:.090)
                            : (e<=1.5?.060:e<=2?.070:e<=2.5?.080:e<=4?.090:.100);
                    trims++;
                    pulse = error > 0 ? left : -right;
                    return pulse;
                }
            }
            double desired = max(-270,min(270,rate + gain*predicted));
            demand += max(-accel*dt,min(accel*dt,desired-demand));
            // Coast early. Use short drive intervals below sustainable servo speed.
            if (demand*desired <= 0) return 0;
            double margin = abs(rate) > .01 ? -0.5 : 0.5;
            if (signum(demand)*predicted <= margin) return 0;
            double ks = demand > 0 ? left : right;
            double ff = .00035*abs(demand);
            return copySign(min(cap,max(ks,ff)),demand);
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
            csv.write("run,time_s,phase,target_deg,target_dps,actual_deg,filtered_dps,error_deg,predicted_deg,demand_dps,power,trims,raw_v,rejected,battery_v,score_deg,fine_deg,lead_s,coast_s,gain,accel,left_ks,right_ks,cap,event\n");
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

    private void record(String event) throws IOException {
        Controller c = control;
        csv.write(run+","+elapsed+","+goal.phase+","+c.target+","+c.rate+","+turret.getAngleDegrees()
                +","+turret.getFilteredSpeed()+","+c.error+","+c.predicted+","+c.demand+","+turret.getPower()
                +","+c.trims+","+turret.getRawSampleVolts()+","+turret.isSampleRejected()
                +","+(battery == null ? Double.NaN : battery.getVoltage())+","+c.score+","+c.fine
                +","+c.lead+","+c.coast+","+c.gain+","+c.accel+","+c.left+","+c.right+","+c.cap+","+event+"\n");
    }

    private void finish(String message) throws IOException {
        turret.stop();
        running = false;
        status = message;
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
                    if (x && !lastX && !b) {
                        Controller next = new Controller();
                        origin = turret.getAngleDegrees();
                        if (!next.valid()) status = "Check Panels settings";
                        else if (!(abs(origin) <= 10) || turret.isSampleRejected()
                                || abs(turret.getFilteredSpeed()) >= 5) status = "Start still near forward";
                        else {
                            control = next;
                            sign = SERVO_SIGN;
                            start = now;
                            elapsed = moving = inside = squared = 0;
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
                    if (turret.getState() == TurretSubsystem.State.FAULT) finish("FAULT");
                    else if (abs(turret.getAngleDegrees()-origin) > 80) finish("TRAVEL_LIMIT");
                    else {
                        if (!turret.isSampleRejected() && goal.rate != 0) {
                            moving += dt;
                            if (abs(control.error) <= control.score) inside += dt;
                            squared += dt*control.error*control.error;
                        }
                        record("");
                    }
                }
            }
        } catch (IOException e) { failed(e); }
        lastX=x; lastA=a; lastB=b;
        telemetry.addLine("Face forward. A saves. Hold X to run. Release or B stops.");
        telemetry.addData("Test",status);
        telemetry.addData("State",turret.getState()+" "+turret.getFault()+" "+turret.getMotionWarning());
        telemetry.addData("Angle / power","%.2f / %.3f",turret.getAngleDegrees(),turret.getPower());
        if (running) telemetry.addData("Target / error","%.2f / %.2f",control.target,control.error);
        if (moving > 0) telemetry.addData("Moving","%.1f%% within %.1f deg, RMS %.2f deg",
                100*inside/moving,control.score,sqrt(squared/moving));
        if (file != null) telemetry.addData("CSV",file.getName());
    }

    @Override public void stop() {
        turret.stop();
        close();
    }
}
