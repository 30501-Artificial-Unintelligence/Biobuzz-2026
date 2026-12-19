package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

import static org.firstinspires.ftc.teamcode.subsystems.TurretCalibration.*;

/** Stationary chassis. Simulated robot-relative bearings, real encoder feedback. */
@Configurable
@TeleOp(name="Turret Tracking Test", group="Test")
public class TurretTrackingTest extends OpMode {
    public static volatile double SPEED_DPS = 30;
    enum Path { FRONT, REAR, ORBIT_CCW, ORBIT_CW, DOUBLE_CCW, DOUBLE_CW }
    private Path path = Path.FRONT;
    private TurretSubsystem turret;
    private boolean ready, running, lastA, lastX, lastLeft, lastRight;
    private double speed, target, bearing, previous, error, worst, seconds, good, square;
    private long start, last;
    private int wraps;
    private String status = "Face forward and tap A", filename = "";
    private BufferedWriter out;

    static double wrap(double deg) {
        return deg - 360 * Math.floor((deg+180)/360);
    }

    // Continuous target path parameterized by degrees traveled, starting at forward.
    static double length(Path p) {
        switch (p) {
            case FRONT: return 240;
            case REAR: return 540;
            case DOUBLE_CCW: case DOUBLE_CW: return 720;
            default: return 360;
        }
    }

    static double position(Path p, double distance) {
        double d = Math.min(distance,length(p));
        switch (p) {
            case FRONT: return d <= 60 ? d : d <= 180 ? 120-d : d-240;
            // 0 -> 210 -> 150 -> 210 -> 0. Cross the seam four times.
            case REAR: return d <= 210 ? d : d <= 270 ? 420-d
                    : d <= 330 ? d-120 : 540-d;
            case ORBIT_CW: case DOUBLE_CW: return -d;
            default: return d;
        }
    }

    @Override public void init() {
        turret = new TurretSubsystem(hardwareMap);
        telemetry.addLine("Clear full rotation. Start, face forward, tap A.");
    }

    private void begin() throws IOException {
        speed = SPEED_DPS;
        if (!(speed >= 15 && speed <= 120)) { status = "Use 15 to 120 deg/s"; return; }
        if (Math.abs(turret.getAngleDegrees()) > 3) {
            status = "Face forward and tap A again";
            ready = false;
            return;
        }
        File dir = new File(AppUtil.FIRST_FOLDER,"turret-logs");
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Log directory");
        File f = File.createTempFile("orbit-"+System.currentTimeMillis()+"-", ".csv",dir);
        filename = f.getName();
        out = new BufferedWriter(new FileWriter(f));
        out.write("time_s,path,speed_dps,moving,target_cont_deg,bearing_deg,angle_deg,error_deg,velocity_dps,power,ticks,wraps,pinion,cpr,ring,kP,kI,kD,kS_left,kS_right,limit,tolerance,state,fault,event\n");
        out.flush();
        wraps = 0;
        seconds = good = square = worst = previous = target = bearing = error = 0;
        ready = false;
        running = true;
        status = "Running";
        start = last = System.nanoTime();
    }

    private void log(double t, boolean moving, String event) throws IOException {
        out.write(t+","+path+","+speed+","+moving+","+target+","+bearing+","
                +turret.getAngleDegrees()+","+error+","+turret.getVelocity()+","+turret.getPower()+","
                +turret.getTicks()+","+wraps+","+PINION_TEETH+","+COUNTS_PER_REV+","+RING_TEETH+","
                +kP+","+kI+","+kD+","+kS_LEFT+","+kS_RIGHT+","+MAX_POWER+","+TOLERANCE_DEG+","
                +turret.getState()+","+turret.getFault().replace(',',' ')+","+event+"\n");
    }

    private void finish(String reason) {
        turret.stop();
        running = ready = false;
        status = reason;
        if (out == null) return;
        try (BufferedWriter writer = out) {
            log((System.nanoTime()-start)*1e-9,false,reason);
        } catch (IOException ex) { status = "CSV error"; }
        finally { out = null; }
    }

    private void stepTracking() throws IOException {
        long now = System.nanoTime();
        double t = (now-start)*1e-9;
        double duration = length(path)/speed;
        if (t >= duration+1) { finish("Done"); return; }
        target = position(path,t*speed);
        bearing = wrap(target);
        if (Math.abs(bearing-previous)>180) wraps++;
        previous = bearing;
        // testPid accepts an unwrapped goal. Lift the bearing onto the nearest turn.
        double angle = turret.getAngleDegrees();
        if (Math.abs(target-angle)>90) { finish("Lost track over 90 deg"); return; }
        turret.testPid(angle+wrap(bearing-angle));
        error = wrap(bearing-turret.getAngleDegrees());
        if (!turret.getFault().isEmpty()) { finish("Fault"); return; }
        boolean moving = t < duration;
        if (moving) {
            double dt = (now-last)*1e-9;
            seconds += dt;
            square += dt*error*error;
            if (Math.abs(error)<=3) good += dt;
            worst = Math.max(worst,Math.abs(error));
        }
        last = now;
        log(t,moving,"sample");
    }

    @Override public void loop() {
        boolean a=gamepad1.a, x=gamepad1.x, l=gamepad1.dpad_left, r=gamepad1.dpad_right;
        try {
            if (running) {
                if (!x || gamepad1.b) finish("Aborted");
                else stepTracking();
            } else if (!x) {
                if ((l && !lastLeft) || (r && !lastRight)) {
                    Path[] paths = Path.values();
                    path = paths[(path.ordinal()+(r?1:-1)+paths.length)%paths.length];
                    seconds = 0;
                    wraps = 0;
                    status = ready ? "Ready" : "Face forward and tap A";
                }
                if (a && !lastA) {
                    turret.zeroForTest();
                    ready = true;
                    status = "Ready";
                    seconds = 0;
                    wraps = 0;
                }
                if (ready) turret.observe();
            } else if (!lastX && ready && !gamepad1.b) {
                turret.observe();
                if (turret.getFault().isEmpty()) begin();
                if (running) stepTracking();
            }
        } catch (IOException ex) { finish("CSV error"); }
        lastA=a; lastX=x; lastLeft=l; lastRight=r;
        telemetry.addData("Path / state",path+" / "+status);
        telemetry.addLine("L/R selects. Face forward, tap A each run. Hold X. Release or B stops.");
        telemetry.addData("Speed / wraps","%.1f / %d",running?speed:SPEED_DPS,wraps);
        telemetry.addData("Pinion / limit / tolerance","%d / %.2f / %.1f",PINION_TEETH,MAX_POWER,TOLERANCE_DEG);
        if (running || seconds>0) {
            telemetry.addData("Bearing / measured / error","%.2f / %.2f / %.2f",bearing,wrap(turret.getAngleDegrees()),error);
            if (seconds>0) telemetry.addData("Moving within 3 deg / RMS / worst","%.1f%% / %.2f / %.2f",
                    100*good/seconds,Math.sqrt(square/seconds),worst);
        }
        if (!turret.getFault().isEmpty()) telemetry.addData("Fault",turret.getFault());
        telemetry.addData("CSV",filename);
    }

    @Override public void stop() { if (turret != null) finish("Stopped"); }
}
