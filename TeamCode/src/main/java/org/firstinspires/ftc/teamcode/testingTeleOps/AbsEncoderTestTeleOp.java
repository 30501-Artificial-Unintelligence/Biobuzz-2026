package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Configurable
@TeleOp(name = "Abs Encoder Test", group = "Test")
public class AbsEncoderTestTeleOp extends OpMode {
    public static volatile double TARGET_DEG = 10.0;
    public static volatile boolean USE_PROFILE = true;
    public static volatile double PROFILE_MAX_DEG_S = 180;
    public static volatile double PROFILE_ACCEL_DEG_S2 = 600;
    public static volatile double PROFILE_KP = 0.0025;
    public static volatile double PROFILE_KD = 0.00015;
    public static volatile double PROFILE_KV = 0.00035;
    public static volatile double PROFILE_KS_LEFT = 0.065;
    public static volatile double PROFILE_KS_RIGHT = 0.075;
    public static volatile double PROFILE_MAX_POWER = 0.10;
    public static volatile double PROFILE_TOLERANCE_DEG = 1.0;
    public static volatile boolean PROFILE_ADAPTIVE_TRIM = true;
    // Fixed pulse fallback when adaptive trim is disabled.
    public static volatile double PROFILE_TRIM_MS = 35;
    public static volatile double PROFILE_TRIM_DEG = 7;

    static void configureProfile(TurretSubsystem turret) {
        turret.setAdaptiveTrim(PROFILE_ADAPTIVE_TRIM);
        turret.setProfileTuning(PROFILE_KS_LEFT, PROFILE_KS_RIGHT, PROFILE_MAX_POWER,
                PROFILE_TOLERANCE_DEG, PROFILE_TRIM_MS, PROFILE_TRIM_DEG);
    }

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
        } else if (gamepad1.x && USE_PROFILE) {
            configureProfile(turret);
            turret.trackProfileForTuning(TARGET_DEG, PROFILE_MAX_DEG_S, PROFILE_ACCEL_DEG_S2,
                    PROFILE_KP, PROFILE_KD, PROFILE_KV);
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
        telemetry.addLine(USE_PROFILE ? "PROFILE: hold X to run, release to stop."
                : "Hold X for PID. Release to stop. Positive angles are left.");
        if (USE_PROFILE && turret.getState() == TurretSubsystem.State.TRACKING) {
            telemetry.addData("Profile deg / deg/s", "%.2f / %.1f",
                    turret.getReferenceDegrees(), turret.getReferenceSpeed());
            if (PROFILE_ADAPTIVE_TRIM) {
                telemetry.addData("Adaptive trim requested / applied ms", "%d / %.1f",
                        turret.getTrimRequestedMs(), turret.getTrimAppliedMs());
            }
            telemetry.addData("Filtered deg/s / trim pulses", "%.1f / %d",
                    turret.getFilteredSpeed(), turret.getTrimCount());
        }
        telemetry.addData("Rejected samples", turret.getRejectedSamples());
        telemetry.addData("Raw / accepted / zero V", "%.3f / %.3f / %.3f",
                turret.getVoltage(), turret.getSampledVoltage(), turret.getZero());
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
