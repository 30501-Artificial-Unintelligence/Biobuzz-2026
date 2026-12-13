package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.subsystems.TurretCalibration;

@TeleOp(name = "Abs Encoder Test", group = "Test")
public class AbsEncoderTestTeleOp extends OpMode {
    private AnalogInput encoder;
    private TurretCalibration calibration;
    private boolean previousA;
    private String status = "Point turret forward, then tap A to save zero.";

    @Override
    public void init() {
        encoder = hardwareMap.get(AnalogInput.class, TurretCalibration.ENCODER_NAME);
        calibration = new TurretCalibration(hardwareMap);
        telemetry.addLine("Encoder only. No servo commands.");
    }

    @Override
    public void start() {
        previousA = gamepad1.a;
    }

    @Override
    public void loop() {
        double volts = encoder.getVoltage();
        if (gamepad1.a && !previousA) {
            if (TurretCalibration.validVoltage(volts)) {
                calibration.saveForward(volts);
                status = "Forward zero saved on Hub. Tap A to replace.";
            } else {
                status = "Invalid reading. Zero unchanged.";
            }
        }
        previousA = gamepad1.a;

        double center = calibration.centerVolts();
        double radians = TurretCalibration.angleRadians(volts, center, TurretCalibration.ENCODER_SIGN);
        telemetry.addLine(status);
        telemetry.addData("Raw encoder", "%.4f V / %.2f deg", volts,
                volts * 360.0 / TurretCalibration.ENCODER_FULL_SCALE_VOLTS);
        telemetry.addData("Forward zero (V)", center);
        telemetry.addData("Zero source", TurretCalibration.CENTER_VOLTS_OVERRIDE < 0 ? "Hub" : "Panels");
        if (Double.isFinite(radians)) {
            telemetry.addData("Turret angle (CCW positive)", "%.2f deg", Math.toDegrees(radians));
            telemetry.addLine("If CCW reads negative, flip ENCODER_SIGN in Panels.");
        } else {
            telemetry.addLine("Check voltage, forward zero and ENCODER_SIGN (+1 or -1).");
        }
    }
}