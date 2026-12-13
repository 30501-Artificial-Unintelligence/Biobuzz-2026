package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.TouchSensor;
import org.firstinspires.ftc.teamcode.subsystems.TurretCalibration;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.utils.TurretHomeSweep;

@Configurable
@TeleOp(name = "Turret Home Test", group = "Test")
public class TurretHomeTestTeleOp extends OpMode {
    public static String SENSOR_NAME = "turretHome";
    public static boolean INVERT_SWITCH = false;
    public static double STEP = 0.005;
    public static double SETTLE_SECONDS = 0.08;

    private TouchSensor sensor;
    private TurretSubsystem turret;
    private TurretCalibration calibration;
    private final TurretHomeSweep sweep = new TurretHomeSweep();
    private boolean a, b, x, y, left, right;
    private boolean lastActive, haveSample, scanInverted;
    private double stableSince;
    private double estimatedForward = Double.NaN;
    private double commanded = Double.NaN;
    private String status = "A sweeps both directions. B cancels.";
    private boolean usableResult, selectingForward;

    @Override
    public void init() {
        sensor = hardwareMap.get(TouchSensor.class, SENSOR_NAME);
        calibration = new TurretCalibration(hardwareMap);
        turret = new TurretSubsystem(hardwareMap);
        // No servo commands until A starts the sweep.
    }

    @Override
    public void init_loop() {
        boolean pressed = sensor.isPressed();
        telemetry.addData("Reed pressed / active", "%s / %s", pressed, pressed != INVERT_SWITCH);
        telemetry.addLine("REV Limit Switch on even digital channel, named " + SENSOR_NAME);
        telemetry.addLine("No movement until Start, then A.");
    }

    @Override
    public void start() {
        a = gamepad1.a; b = gamepad1.b; x = gamepad1.x; y = gamepad1.y;
        left = gamepad1.dpad_left; right = gamepad1.dpad_right;
    }

    @Override
    public void loop() {
        double now = nowSeconds();
        boolean pressed = sensor.isPressed();
        boolean pressedA = gamepad1.a && !a;
        boolean pressedB = gamepad1.b && !b;
        boolean pressedX = gamepad1.x && !x;
        boolean pressedY = gamepad1.y && !y;
        int delta = (gamepad1.dpad_right && !right ? 1 : 0)
                - (gamepad1.dpad_left && !left ? 1 : 0);
        a = gamepad1.a; b = gamepad1.b; x = gamepad1.x; y = gamepad1.y;
        left = gamepad1.dpad_left; right = gamepad1.dpad_right;

        if (pressedB) {
            sweep.cancel();
            usableResult = false;
            status = sweep.message();
        } else if (pressedA && !sweep.running()) {
            scanInverted = INVERT_SWITCH;
            haveSample = false;
            usableResult = false;
            selectingForward = false;
            estimatedForward = Double.NaN;
            sweep.start(now, STEP, SETTLE_SECONDS);
            if (sweep.running()) command(sweep.command());
            status = sweep.message();
        }
        boolean active = pressed != (sweep.running() ? scanInverted : INVERT_SWITCH);
        if (!haveSample || active != lastActive) {
            stableSince = now;
            lastActive = active;
            haveSample = true;
        }
        if (sweep.running()) {
            sweep.update(now, active, now - stableSince >= 0.03);
            if (sweep.running()) command(sweep.command());
            usableResult = sweep.complete();
            status = sweep.message();
            if (usableResult) {
                estimatedForward = calibration.forwardFromSweep(sweep.midpoint(), scanInverted);
            }
        } else if (!pressedB && !pressedA) {
            if (pressedX && usableResult) {
                double candidate = Double.isNaN(estimatedForward) ? sweep.midpoint() : estimatedForward;
                if (candidate > 0 && candidate < 1) {
                    command(candidate);
                    selectingForward = true;
                } else {
                    status = "Forward outside servo travel. Check indexing before recalibrating.";
                }
            }
            if (delta != 0 && Double.isFinite(commanded)) {
                selectingForward = usableResult;
                command(commanded + delta * (gamepad1.right_bumper ? 0.010 : 0.001));
            }
            if (pressedY) {
                if (!usableResult) {
                    status = "Complete a successful sweep before saving.";
                } else if (calibration.saveHomeSweep(commanded, sweep.upLow(), sweep.upHigh(),
                        sweep.downLow(), sweep.downHigh(), scanInverted, sweep.step())) {
                    estimatedForward = commanded;
                    status = "Forward position and both switch ranges saved across power cycles.";
                } else {
                    status = "Save failed. Forward must be strictly inside 0..1.";
                }
            }
        }
        telemetry.addLine(status);
        telemetry.addData("Sweep", sweep.state());
        telemetry.addData("Reed pressed / active", "%s / %s", pressed, active);
        telemetry.addData("Servo command", "%.4f", commanded);
        telemetry.addLine("A sweep | B cancel | X forward or midpoint | Y save forward and ranges");
        telemetry.addLine("D-pad left/right trim. Hold RB for 0.010 steps.");
        if (usableResult) {
            if (Double.isFinite(estimatedForward)) {
                telemetry.addData("Estimated forward (X)", "%.4f", estimatedForward);
                if (estimatedForward <= 0 || estimatedForward >= 1) {
                    telemetry.addLine("Forward outside servo travel. Check indexing.");
                }
            } else {
                telemetry.addLine("First reed calibration. X moves to switch midpoint.");
            }
            telemetry.addData("Increasing low / high", "%.4f / %.4f", sweep.upLow(), sweep.upHigh());
            telemetry.addData("Decreasing low / high", "%.4f / %.4f", sweep.downLow(), sweep.downHigh());
            double degrees = Math.toDegrees(TurretCalibration.TURRET_TRAVEL_RAD) * TurretCalibration.SERVO_SIGN;
            double reference = selectingForward ? commanded : estimatedForward;
            if (Double.isFinite(reference)) {
                double gapMid = (0.5 - reference) * degrees + 180.0;
                telemetry.addData("Estimated gap center / width (deg)", "%.1f / %.1f",
                        Math.IEEEremainder(gapMid, 360.0), 360.0 - Math.abs(degrees));
            }
            telemetry.addData("Increasing degrees from current command", "%.2f / %.2f",
                    (sweep.upLow() - commanded) * degrees, (sweep.upHigh() - commanded) * degrees);
            telemetry.addData("Decreasing degrees from current command", "%.2f / %.2f",
                    (sweep.downLow() - commanded) * degrees, (sweep.downHigh() - commanded) * degrees);
            telemetry.addLine("Degrees use nominal servo travel. Visually align forward before Y.");
        }
        double[] saved = calibration.savedHomeSweep();
        if (saved != null) {
            telemetry.addData("Saved forward", "%.4f", saved[0]);
            telemetry.addData("Saved increasing range", "%.4f / %.4f", saved[1], saved[2]);
            telemetry.addData("Saved decreasing range", "%.4f / %.4f", saved[3], saved[4]);
        }
    }

    protected double nowSeconds() { return System.nanoTime() * 1e-9; }

    private void command(double position) {
        turret.setTuningPosition(position);
        commanded = turret.getCommandedPosition();
    }

    @Override
    public void stop() {
        sweep.cancel();
        if (turret != null) turret.stop();
    }
}
