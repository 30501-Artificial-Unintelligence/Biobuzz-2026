package org.firstinspires.ftc.teamcode.TeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem_Motor;
import org.firstinspires.ftc.teamcode.subsystems.StopperSubsystem;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

@Configurable
@TeleOp(name = "Transfer Test", group = "Tests")
public class TransferTest extends OpMode {
    public static volatile int INTAKE_RPM = 2800, FEED_RPM = 2800;
    public static volatile int OPEN_MS = 300, RUN_MS = 1000;

    private IntakeSubsystem_Motor rollers;
    private StopperSubsystem gate;
    private boolean locked, open, manualOpen, prevA, prevLB, prevPad;
    private boolean burst, running;
    private int in, out, delay, duration;
    private long openedAt, startedAt;
    private String status = "Ready", logStatus = "No runs yet";
    private final StringBuilder csv = new StringBuilder(32768);

    @Override public void init() {
        rollers = new IntakeSubsystem_Motor(hardwareMap);
        gate = new StopperSubsystem(hardwareMap);
        telemetry.addLine("Release controls before START. B stops and closes.");
    }

    @Override public void start() {
        locked = true;
        telemetry.setMsTransmissionInterval(100);
    }

    private void setOpen(boolean value) {
        if (open == value) return;
        if (value) gate.on(); else gate.off();
        open = value;
    }

    private static int limit(int v, int max) {
        return Math.max(0, Math.min(max, v));
    }

    @Override public void loop() {
        boolean lb = gamepad1.left_bumper, both = gamepad1.right_bumper;
        boolean x = gamepad1.x, y = gamepad1.y, a = gamepad1.a;
        boolean pad = gamepad1.dpad_up || gamepad1.dpad_down
                || gamepad1.dpad_left || gamepad1.dpad_right;
        long now = System.nanoTime();
        if (gamepad1.b || locked) {
            finish("Release controls");
            locked = gamepad1.b || lb || both || x || y || a || pad;
        } else if (burst) {
            if (!lb) { finish("Released"); locked = true; }
            else if (!running && now - openedAt >= delay * 1000000L) {
                beginFeed();
            } else if (running && now - startedAt >= duration * 1000000L) {
                finish("Complete - release LB");
                locked = true;
            }
        } else if (lb && !prevLB) {
            rollers.off();
            manualOpen = false;
            in = limit(INTAKE_RPM, 6000);
            out = limit(FEED_RPM, 6000);
            delay = limit(OPEN_MS, 2000);
            duration = Math.max(50, limit(RUN_MS, 3000));
            csv.setLength(0);
            csv.append("since_open_ms,since_motor_start_ms,phase,intake_target,feed_target,intake_rpm,feed_rpm\n");
            setOpen(true);
            openedAt = System.nanoTime();
            burst = true;
            status = "Opening";
            if (delay == 0) {
                beginFeed();
            }
        } else if (!lb) {
            if (!x && !y && !both) {
                if (a && !prevA) manualOpen = !manualOpen;
                if (pad && !prevPad) {
                    INTAKE_RPM = gamepad1.dpad_down || gamepad1.dpad_left ? 2200 : 2800;
                    FEED_RPM = gamepad1.dpad_down || gamepad1.dpad_right ? 2200 : 2800;
                }
            }
            setOpen(manualOpen);
            rollers.setRpms(x || both ? limit(INTAKE_RPM, 6000) : 0,
                            y || both ? limit(FEED_RPM, 6000) : 0);
            status = x || y || both ? "Manual" : "Ready";
        }
        prevLB = lb;
        prevA = a;
        prevPad = pad;
        double i = rollers.getIntakeRpm(), f = rollers.getFeedRpm();
        if (burst) {
            long sample = System.nanoTime();
            csv.append((sample - openedAt) / 1e6).append(',');
            if (running) csv.append((sample - startedAt) / 1e6);
            csv.append(',').append(status).append(',').append(rollers.getIntakeTargetRpm())
               .append(',').append(rollers.getFeedTargetRpm()).append(',').append(i)
               .append(',').append(f).append('\n');
        }
        telemetry.addData("State", status + (open ? " | OPEN" : " | CLOSED"));
        telemetry.addData("Intake / feed set", "%d / %d RPM", burst ? in : limit(INTAKE_RPM,6000),
                burst ? out : limit(FEED_RPM,6000));
        telemetry.addData("Measured", "%.0f / %.0f RPM", i, f);
        telemetry.addData("Open delay / run (ms)", "%d / %d", burst ? delay : limit(OPEN_MS,2000),
                burst ? duration : Math.max(50,limit(RUN_MS,3000)));
        telemetry.addLine("Hold LB: timed burst | B: stop + close | A: toggle gate");
        telemetry.addLine("Hold X: intake | Y: feed | RB: both (gate unchanged)");
        telemetry.addLine("Pad up 28/28, down 22/22, left 22/28, right 28/22 (x100)");
        telemetry.addData("Last CSV", logStatus);
    }

    private void beginFeed() {
        startedAt = System.nanoTime();
        rollers.setRpms(in, out);
        running = true;
        status = "Feeding";
    }

    private void finish(String reason) {
        rollers.off();
        setOpen(false);
        manualOpen = false;
        status = reason;
        if (!burst) return;
        burst = running = false;
        // Write only after stopping, so storage latency cannot skew the burst.
        try {
            File base = hardwareMap.appContext.getExternalFilesDir(null);
            if (base == null) throw new IOException("No external files directory");
            File file = File.createTempFile("transfer_" + in + "_" + out + "_", ".csv", base);
            try (FileWriter writer = new FileWriter(file)) {
                writer.write(csv.toString());
            }
            logStatus = file.getAbsolutePath();
        } catch (IOException | SecurityException e) {
            logStatus = "Save failed: " + e.getMessage();
        }
    }

    @Override public void stop() {
        if (rollers != null && gate != null) finish("Stopped");
    }
}
