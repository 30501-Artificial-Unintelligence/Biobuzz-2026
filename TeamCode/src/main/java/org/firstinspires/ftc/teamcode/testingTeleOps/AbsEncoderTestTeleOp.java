package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.subsystems.TurretCalibration;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@TeleOp(name = "Abs Encoder Test", group = "Test")
public class AbsEncoderTestTeleOp extends OpMode {
    private AnalogInput encoder;
    private TurretCalibration calibration;
    private TurretSubsystem turret;
    private boolean previousA, previousB, previousX, previousY, previousLeft, previousRight;
    private double minVolts;
    private double maxVolts;
    private double previousAngle = Double.NaN;
    private double previousCenter = Double.NaN;
    private int previousSign;
    private long previousNs;
    private String status = "A saves the encoder zero for this test only.";

    @Override
    public void init() {
        encoder = hardwareMap.get(AnalogInput.class, TurretCalibration.ENCODER_NAME);
        calibration = new TurretCalibration(hardwareMap);
        telemetry.addLine("Passive until X. X commands both servos to SERVO_CENTER.");
    }

    @Override
    public void start() {
        minVolts = Double.POSITIVE_INFINITY;
        maxVolts = Double.NEGATIVE_INFINITY;
        previousB = gamepad1.b;
        previousA = gamepad1.a;
        previousX = gamepad1.x;
        previousY = gamepad1.y;
        previousLeft = gamepad1.dpad_left;
        previousRight = gamepad1.dpad_right;
    }

    @Override
    public void loop() {
        if (gamepad1.x && !previousX) {
            if (turret == null) turret = new TurretSubsystem(hardwareMap);
            turret.setTuningPosition(TurretCalibration.SERVO_CENTER);
        }
        if (turret != null) {
            double step = gamepad1.right_bumper ? 0.010 : 0.001;
            int delta = (gamepad1.dpad_right && !previousRight ? 1 : 0)
                    - (gamepad1.dpad_left && !previousLeft ? 1 : 0);
            if (delta != 0) turret.setTuningPosition(turret.getCommandedPosition() + delta * step);
            if (gamepad1.y && !previousY) {
                status = calibration.saveServoCenter(turret.getCommandedPosition())
                        ? "Servo center saved on Hub for future power cycles."
                        : "Center save failed. Use a position strictly between 0 and 1.";
            }
            telemetry.addData("Servo command (record this)", "%.4f", turret.getCommandedPosition());
            telemetry.addLine("D-pad left/right +/-0.001. Hold RB for 0.010.");
            telemetry.addLine("Y saves SERVO_CENTER on the Hub across restarts.");
        } else {
            telemetry.addLine("Passive. Tap X to command both servos to SERVO_CENTER.");
        }
        previousX = gamepad1.x;
        previousY = gamepad1.y;
        previousLeft = gamepad1.dpad_left;
        previousRight = gamepad1.dpad_right;
        telemetry.addData("SERVO_CENTER", "%.4f", TurretCalibration.SERVO_CENTER);

        double volts = encoder.getVoltage();
        if (gamepad1.b && !previousB) {
            minVolts = Double.POSITIVE_INFINITY;
            maxVolts = Double.NEGATIVE_INFINITY;
        }
        previousB = gamepad1.b;
        // Record raw samples independently of the calibrated angle scale.
        // The shaft wraps, so these extrema are not the physical turret stops.
        if (Double.isFinite(volts) && volts >= 0.0) {
            minVolts = Math.min(minVolts, volts);
            maxVolts = Math.max(maxVolts, volts);
        }
        if (minVolts <= maxVolts) {
            telemetry.addData("Min / max (V)", "%.4f / %.4f", minVolts, maxVolts);
            telemetry.addData("Span (V)", "%.4f", maxVolts - minVolts);
        } else {
            telemetry.addLine("Waiting for a valid voltage sample.");
        }
        telemetry.addLine("B resets the voltage range.");
        if (gamepad1.a && !previousA) {
            if (TurretCalibration.validVoltage(volts)) {
                calibration.saveForward(volts);
                status = "Test encoder zero saved on Hub. Tap A to replace.";
            } else {
                status = "Invalid reading. Zero unchanged.";
            }
        }
        previousA = gamepad1.a;

        double center = calibration.centerVolts();
        int sign = TurretCalibration.ENCODER_SIGN;
        long now = System.nanoTime();
        if (center != previousCenter || sign != previousSign
                || (now - previousNs) * 1e-9 > TurretCalibration.MAX_SAMPLE_GAP_S) {
            previousAngle = Double.NaN;
        }
        previousCenter = center;
        previousSign = sign;
        previousNs = now;

        double principal = TurretCalibration.angleRadians(volts, center, sign);
        boolean ambiguous = !Double.isFinite(previousAngle) && TurretCalibration.ambiguous(principal);
        double radians = ambiguous ? Double.NaN : TurretCalibration.unwrap(principal, previousAngle);
        previousAngle = radians;
        telemetry.addLine(status);
        telemetry.addData("Raw encoder", "%.4f V / %.2f deg", volts,
                (volts - TurretCalibration.ENCODER_MIN_VOLTS) * 360.0 / TurretCalibration.ENCODER_SPAN_VOLTS);
        telemetry.addData("Forward zero (V)", center);
        telemetry.addData("Zero source", TurretCalibration.CENTER_VOLTS_OVERRIDE < 0 ? "Hub" : "Panels");
        if (ambiguous) {
            telemetry.addLine("Turn unknown. Move turret near forward to resolve.");
        } else if (Double.isFinite(radians)) {
            telemetry.addData("Turret angle (CCW positive)", "%.2f deg", Math.toDegrees(radians));
            telemetry.addLine("If CCW reads negative, flip ENCODER_SIGN in Panels.");
        } else {
            telemetry.addLine("Check voltage, forward zero and ENCODER_SIGN (+1 or -1).");
        }
    }
}
