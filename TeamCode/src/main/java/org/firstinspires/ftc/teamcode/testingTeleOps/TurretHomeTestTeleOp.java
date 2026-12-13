package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import org.firstinspires.ftc.teamcode.subsystems.TurretCalibration;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.utils.TurretHomeSweep;

@Configurable
@TeleOp(name = "Turret Home Test", group = "Test")
public class TurretHomeTestTeleOp extends OpMode {
    public static String SENSOR_NAME = "turretHome";
    public static boolean ACTIVE_LOW = true;
    public static double THRESHOLD_VOLTS = 1.65;
    public static double STEP = 0.005;
    public static double SETTLE_SECONDS = 0.08;

    private AnalogInput sensor;
    private TurretSubsystem turret;
    private TurretCalibration calibration;
    private final TurretHomeSweep sweep = new TurretHomeSweep();
    private boolean a, b, x, y, left, right;
    private boolean lastActive, haveSample, scanLow;
    private double stableSince, scanThreshold;
    private double commanded = Double.NaN;
    private String status = "A sweeps both directions. B cancels.";
    private boolean usableResult;

    @Override
    public void init() {
        sensor = hardwareMap.get(AnalogInput.class, SENSOR_NAME);
        calibration = new TurretCalibration(hardwareMap);
        turret = new TurretSubsystem(hardwareMap);
        // No servo commands until A starts the sweep.
    }

    @Override
    public void init_loop() {
        telemetry.addData("Home voltage (V)", sensor.getVoltage());
        telemetry.addData("Active below threshold", ACTIVE_LOW);
        telemetry.addData("Threshold (V)", THRESHOLD_VOLTS);
        telemetry.addLine("Configure as Analog Input named " + SENSOR_NAME);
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
        double volts = sensor.getVoltage();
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
            if (Double.isFinite(volts) && volts >= 0 && Double.isFinite(THRESHOLD_VOLTS)
                    && THRESHOLD_VOLTS > 0 && THRESHOLD_VOLTS < 3.3) {
                scanLow = ACTIVE_LOW;
                scanThreshold = THRESHOLD_VOLTS;
                haveSample = false;
                usableResult = false;
                sweep.start(now, STEP, SETTLE_SECONDS);
                if (sweep.running()) command(sweep.command());
                status = sweep.message();
            } else {
                status = "Invalid sensor reading or threshold.";
            }
        }
        boolean polarity = sweep.running() ? scanLow : ACTIVE_LOW;
        double threshold = sweep.running() ? scanThreshold : THRESHOLD_VOLTS;
        boolean active = polarity ? volts < threshold : volts > threshold;
        if (!haveSample || active != lastActive) {
            stableSince = now;
            lastActive = active;
            haveSample = true;
        }
        if (sweep.running()) {
            if (!Double.isFinite(volts) || volts < 0) {
                sweep.cancel();
                status = "Invalid voltage. Sweep cancelled.";
            } else {
                sweep.update(now, active, now - stableSince >= 0.03);
                if (sweep.running()) command(sweep.command());
                usableResult = sweep.complete();
                status = sweep.message();
            }
        } else if (!pressedB && !pressedA) {
            if (pressedX && usableResult) command(sweep.midpoint());
            if (delta != 0 && Double.isFinite(commanded)) {
                command(commanded + delta * (gamepad1.right_bumper ? 0.010 : 0.001));
            }
            if (pressedY) {
                if (!usableResult) {
                    status = "Complete a successful sweep before saving.";
                } else if (calibration.saveHomeSweep(commanded, sweep.upLow(), sweep.upHigh(),
                        sweep.downLow(), sweep.downHigh(), scanThreshold, scanLow, sweep.step())) {
                    status = "Forward position and both switch ranges saved across power cycles.";
                } else {
                    status = "Save failed. Forward must be strictly inside 0..1.";
                }
            }
        }
        telemetry.addLine(status);
        telemetry.addData("Sweep", sweep.state());
        telemetry.addData("Home voltage / active", "%.4f / %s", volts, active);
        telemetry.addData("Servo command", "%.4f", commanded);
        telemetry.addLine("A sweep | B cancel | X home midpoint | Y save forward and ranges");
        telemetry.addLine("D-pad left/right trim. Hold RB for 0.010 steps.");
        if (usableResult) {
            telemetry.addData("Increasing low / high", "%.4f / %.4f", sweep.upLow(), sweep.upHigh());
            telemetry.addData("Decreasing low / high", "%.4f / %.4f", sweep.downLow(), sweep.downHigh());
            double degrees = Math.toDegrees(TurretCalibration.TURRET_TRAVEL_RAD) * TurretCalibration.SERVO_SIGN;
            telemetry.addData("Increasing estimated degrees from current forward", "%.2f / %.2f",
                    (sweep.upLow() - commanded) * degrees, (sweep.upHigh() - commanded) * degrees);
            telemetry.addData("Decreasing estimated degrees from current forward", "%.2f / %.2f",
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
