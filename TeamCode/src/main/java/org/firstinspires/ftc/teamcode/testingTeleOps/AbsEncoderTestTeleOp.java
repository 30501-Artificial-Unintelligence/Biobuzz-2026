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
    private boolean previousA, previousB;
    private String message = "Align physically forward, tap A with X released.";

    @Override
    public void init() {
        turret = new TurretSubsystem(hardwareMap);
        telemetry.addLine(message);
    }

    @Override
    public void loop() {
        boolean faulted = turret.getState() == TurretSubsystem.State.FAULT;
        if (faulted) {
            // Never restart on a held X or overwrite the forward calibration during recovery.
            boolean reset = !gamepad1.x && gamepad1.b && !previousB;
            turret.observeTestFault(reset);
            if (reset) message = "Saved forward unchanged.";
        } else if (gamepad1.x) {
            turret.trackForTuning(Math.toRadians(TARGET_DEG));
        } else {
            if (gamepad1.a && !previousA) {
                message = turret.saveForward() ? "Forward saved on Hub" : "Invalid encoder voltage";
            }
            turret.observe();
        }
        previousA = gamepad1.a;
        previousB = gamepad1.b;
        if (turret.getState() == TurretSubsystem.State.FAULT) {
            telemetry.addLine(Double.isFinite(turret.getAngleDegrees())
                    ? "PWM off. Release X, tap B to clear, then hold X to retry."
                    : "Release X, face forward, tap B to reuse saved zero.");
        } else if (turret.getState() == TurretSubsystem.State.START_NEAR_FORWARD) {
            telemetry.addLine("Release X and turn to forward to resume with saved zero.");
        } else {
            telemetry.addLine(message);
        }
        telemetry.addLine("Hold X for PID. Release to stop. Positive angles are left.");
        telemetry.addData("Encoder V / zero", "%.3f / %.3f", turret.getVoltage(), turret.getZero());
        telemetry.addData("Target / actual deg", "%.2f / %.2f", TARGET_DEG, turret.getAngleDegrees());
        telemetry.addData("Error deg / power", "%.2f / %.3f", turret.getErrorDegrees(), turret.getPower());
        telemetry.addData("State", "%s %s", turret.getState(), turret.getFault());
        if (!turret.getMotionWarning().isEmpty()) {
            telemetry.addData("WARNING - release X to stop", turret.getMotionWarning());
        }
        telemetry.addData("Aligned", turret.isAligned());
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
