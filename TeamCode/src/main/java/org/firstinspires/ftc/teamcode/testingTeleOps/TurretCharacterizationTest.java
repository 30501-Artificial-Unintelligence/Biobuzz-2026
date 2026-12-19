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

@Configurable
@TeleOp(name="Turret Characterization Test", group="Test")
public class TurretCharacterizationTest extends OpMode {
    public static volatile double JOG_POWER = .04;
    // Increase only after checking both directions with short jogs.
    public static volatile double SWEEP_MAX = .15;
    public static volatile double TARGET_DEG = 10;
    private enum Mode { PASSIVE, JOG, FRICTION, VELOCITY, PID, STEPS }
    private static final double[] SPEED = {.02,.04,.06,.08,.10,.12,.15};
    private static final double[] STEP = {10,30,50,60,90,180};
    private TurretSubsystem turret;
    private Mode mode = Mode.PASSIVE;
    private boolean running, prevX, prevA, prevLeft, prevRight;
    private int origin, leg;
    private long start, legStart;
    private double request, target, setting, peak = .15;
    private int jogStartTicks, jogDelta;
    private double jogCommand, jogDegrees;
    private boolean haveJog;
    private double[] levels = SPEED;
    private String status = "Idle", file = "";
    private BufferedWriter csv;
    private VoltageSensor battery;

    @Override public void init() {
        turret = new TurretSubsystem(hardwareMap);
        origin = turret.getTicks();
        for (VoltageSensor v : hardwareMap.voltageSensor) { battery = v; break; }
        telemetry.addLine("PWM off. Start, A for zero, turn by hand first.");
    }

    private void begin(long now) throws IOException {
        if (mode == Mode.PASSIVE || !turret.getFault().isEmpty()) return;
        if ((mode == Mode.PID || mode == Mode.STEPS) && Math.abs(turret.getAngleDegrees()) > 180) {
            status = "Face forward and press A first";
            return;
        }
        setting = mode == Mode.JOG ? JOG_POWER : TARGET_DEG;
        if ((mode == Mode.JOG && !(Math.abs(setting) <= .20))
                || (mode == Mode.PID && !(Math.abs(setting) <= 180))) {
            status = "Check JOG_POWER or TARGET_DEG";
            return;
        }
        if (mode == Mode.JOG) {
            peak = Math.max(.15,Math.abs(setting));
            jogStartTicks = turret.getTicks();
            jogCommand = setting;
            haveJog = false;
        } else if (mode == Mode.FRICTION || mode == Mode.VELOCITY) {
            peak = SWEEP_MAX;
            if (!(peak >= .15 && peak <= .20)) {
                status = "SWEEP_MAX must be 0.15 to 0.20";
                return;
            }
            levels = peak == .15 ? SPEED : new double[]{.02,.04,.06,.08,.10,.12,.15,(.15+peak)/2,peak};
        }
        File folder = new File(AppUtil.FIRST_FOLDER,"turret-logs");
        if (!folder.isDirectory() && !folder.mkdirs()) throw new IOException("Cannot create log directory");
        File log = File.createTempFile("incremental-"+System.currentTimeMillis()+"-", ".csv", folder);
        file = log.getName();
        csv = new BufferedWriter(new FileWriter(log));
        csv.write("time_s,mode,leg,leg_s,ticks,angle_deg,velocity_dps,target_deg,error_deg,open_loop,power,volts,cpr,pinion,ring,encoder_sign,servo_sign,kP,kI,kD,kS_left,kS_right,limit,tolerance,state,fault,event\n");
        csv.flush();
        leg = 0;
        start = legStart = now;
        status = "Running";
        running = true;
    }

    private void log(long now, String event) throws IOException {
        csv.write((now-start)*1e-9+","+mode+","+leg+","+(now-legStart)*1e-9+","
                +turret.getTicks()+","+turret.getAngleDegrees()+","+turret.getVelocity()+","
                +target+","+turret.getErrorDegrees()+","+request+","+turret.getPower()+","
                +(battery == null ? Double.NaN : battery.getVoltage())+","+COUNTS_PER_REV+","
                +PINION_TEETH+","+RING_TEETH+","+ENCODER_SIGN+","+SERVO_SIGN+","
                +kP+","+kI+","+kD+","+kS_LEFT+","+kS_RIGHT+","+MAX_POWER+","+TOLERANCE_DEG+","
                +turret.getState()+","+turret.getFault().replace(',',' ')+","+event+"\n");
    }

    private void finish(String reason) {
        turret.stop();
        if (running && mode == Mode.JOG) {
            jogDelta = turret.getTicks()-jogStartTicks;
            jogDegrees = jogDelta*degreesPerTick();
            haveJog = true;
        }
        running = false;
        status = reason;
        if (csv == null) return;
        try (BufferedWriter writer = csv) {
            log(System.nanoTime(),reason);
        } catch (IOException e) { status = "Log error " + e.getMessage(); }
        finally { csv = null; }
    }

    private void run(long now) throws IOException {
        double elapsed = (now-legStart)*1e-9;
        double duration;
        int count;
        request = target = Double.NaN;
        switch (mode) {
            case JOG:
                duration = .5;
                count = 1;
                request = setting;
                break;
            case FRICTION:
                // 29 rising steps, 1 s at peak, 29 falling steps and 0.75 s neutral.
                duration = 16.25;
                count = 2;
                int n = (int)(elapsed/.25);
                int level = Math.max(0, Math.min(30, Math.min(n+1,62-n)));
                request = (leg == 0 ? 1 : -1)*peak*(level/30.0);
                break;
            case VELOCITY:
                duration = 2;
                count = levels.length*2;
                request = elapsed < 1.25 ? levels[leg/2]*(leg%2 == 0 ? 1 : -1) : 0;
                break;
            case PID:
                duration = 4;
                count = 1;
                target = setting;
                break;
            case STEPS:
                duration = 3;
                count = STEP.length*4;
                target = leg%2 == 1 ? 0 : STEP[leg/4]*(leg%4 == 0 ? 1 : -1);
                break;
            default: finish("Invalid mode"); return;
        }
        if (elapsed >= duration) {
            if (leg+1 == count) { finish("Done"); return; }
            leg++;
            legStart = now;
            run(now);
            return;
        }
        if (Double.isNaN(target)) turret.testPower(request,peak);
        else turret.testPid(target);
        log(now,"sample");
        if (!turret.getFault().isEmpty()) finish("Fault");
    }

    @Override public void loop() {
        boolean x = gamepad1.x, a = gamepad1.a, left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        try {
            if (running && (!x || gamepad1.b)) finish("Aborted");
            if (!running) {
                if (!x && (left && !prevLeft || right && !prevRight)) {
                    Mode[] modes = Mode.values();
                    mode = modes[(mode.ordinal() + (right ? 1 : -1) + modes.length)%modes.length];
                    status = "Idle";
                }
                if (!x && a && !prevA) {
                    turret.zeroForTest();
                    origin = turret.getTicks();
                    status = "Zero set";
                }
                turret.observe();
                if (x && !prevX && !gamepad1.b) begin(System.nanoTime());
            }
            if (running) run(System.nanoTime());
        } catch (IOException e) { finish("Log error"); status += " " + e.getMessage(); }
        prevX=x; prevA=a; prevLeft=left; prevRight=right;
        telemetry.addData("Test / status / leg", "%s / %s / %d",mode,status,leg+1);
        telemetry.addLine("A zero. D-pad L/R selects. Hold X to run. Release or B stops.");
        telemetry.addLine("Clear full rotation. Open loop independent of MAX_POWER.");
        if (mode == Mode.JOG) {
            telemetry.addData("JOG_POWER (0.5 s)", "%.3f", running ? setting : JOG_POWER);
            if (haveJog) telemetry.addData("Last jog request / ticks / deg","%.3f / %d / %.2f",
                    jogCommand,jogDelta,jogDegrees);
        }
        telemetry.addData("Raw / delta ticks", "%d / %d",turret.getTicks(),turret.getTicks()-origin);
        telemetry.addData("Expected ticks per turret turn",360/Math.abs(degreesPerTick()));
        telemetry.addData("Angle / deg per s / power","%.2f / %.2f / %.3f",
                turret.getAngleDegrees(),turret.getVelocity(),turret.getPower());
        if (mode == Mode.FRICTION || mode == Mode.VELOCITY) {
            double limit = running ? peak : SWEEP_MAX;
            telemetry.addData("Peak / duration (s)", "%.3f / %.1f", limit,
                    mode == Mode.FRICTION ? 32.5 : (limit > .15 ? 36.0 : 28.0));
        }
        if (!turret.getFault().isEmpty()) telemetry.addData("Request at fault",request);
        if (running) telemetry.addData("Target / open loop","%.2f / %.3f",target,request);
        telemetry.addData("State",turret.getState()+" "+turret.getFault());
        telemetry.addData("CSV",file);
    }

    @Override public void stop() { if (turret != null) finish("Stopped"); }
}
