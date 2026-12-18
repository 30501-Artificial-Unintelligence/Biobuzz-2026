package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Configurable
@TeleOp(name = "Abs Encoder Test", group = "Test")
public class AbsEncoderTestTeleOp extends OpMode {
    public static volatile double TARGET_DEG = 10.0;
    private TurretSubsystem turret;
    private boolean previousA;
    private String message = "Align physically forward, tap A with X released.";

    @Override
    public void init() {
        turret = new TurretSubsystem(hardwareMap);
        telemetry.addLine(message);
    }

    @Override
    public void loop() {
        if (gamepad1.x) {
            turret.setTargetAngleRadians(Math.toRadians(TARGET_DEG));
        } else {
            if (gamepad1.a && !previousA) {
                message = turret.saveForward() ? "Forward saved on Hub" : "Invalid encoder voltage";
            }
            turret.observe();
        }
        previousA = gamepad1.a;
        telemetry.addLine(message);
        telemetry.addLine("Hold X for PID. Release to stop. Positive angles are left.");
        telemetry.addData("Encoder V / zero", "%.3f / %.3f", turret.getVoltage(), turret.getZero());
        telemetry.addData("Target / actual deg", "%.2f / %.2f", TARGET_DEG, turret.getAngleDegrees());
        telemetry.addData("Error deg / power", "%.2f / %.3f", turret.getErrorDegrees(), turret.getPower());
        telemetry.addData("State", "%s %s", turret.getState(), turret.getFault());
        telemetry.addData("Aligned", turret.isAligned());
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
