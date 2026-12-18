package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem_Motor;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystemFF;
import org.firstinspires.ftc.teamcode.subsystems.StopperSubsystem;

@Configurable
@TeleOp(name = "shooterTest", group = "Test")
public class shooterTest extends OpMode {
    public static volatile boolean USE_MOTOR_TWO_ENCODER = true;
    public static volatile double TEST_RPM = 2500.0;

    private ShooterSubsystemFF shooter;
    private IntakeSubsystem_Motor transfer;
    private StopperSubsystem stopper;
    private boolean second;
    private boolean verified;
    private boolean fault;
    private long probeStart;
    private long feedStart;

    @Override
    public void init() {
        // Disable only the two turret channels. The stopper still needs PWM.
        hardwareMap.get(ServoImplEx.class, "turretServo").setPwmDisable();
        hardwareMap.get(ServoImplEx.class, "turretServo2").setPwmDisable();
        shooter = new ShooterSubsystemFF(hardwareMap);
        transfer = new IntakeSubsystem_Motor(hardwareMap);
        stopper = new StopperSubsystem(hardwareMap);
        second = USE_MOTOR_TWO_ENCODER;
        shooter.selectEncoder(second);
        telemetry.addLine("Turret PWM off. Secure turret before spinning up.");
    }

    @Override
    public void loop() {
        boolean spin = gamepad1.right_trigger > 0.5;
        long now = System.nanoTime();
        // Changing the source requires a trigger release and a fresh low-power check.
        if (!spin) {
            second = USE_MOTOR_TWO_ENCODER;
            shooter.selectEncoder(second);
            verified = false;
            fault = false;
            probeStart = 0;
        }
        double one = shooter.readEncoderRpm(false);
        double two = shooter.readEncoderRpm(true);
        double rpm = second ? two : one;
        double target = TEST_RPM;
        if (spin && (second != USE_MOTOR_TWO_ENCODER || !Double.isFinite(target)
                || target <= 0 || target > ShooterSubsystemFF.MAX_RPM
                || !Double.isFinite(rpm) || rpm < -50 || (verified && rpm <= 0))) {
            fault = true;
        }

        if (!spin || fault) {
            shooter.stop();
        } else if (!verified) {
            if (probeStart == 0) probeStart = now;
            shooter.probeEncoders();
            if (now - probeStart >= 250_000_000L && rpm > 100) {
                verified = true;
            } else if (now - probeStart >= 1_000_000_000L) {
                fault = true;
                shooter.stop();
            }
        } else {
            shooter.setTargetRpm(target);
            shooter.update(true);
        }

        boolean ready = shooter.isReady();
        if (gamepad1.right_bumper && ready) {
            if (feedStart == 0) feedStart = now;
            stopper.on();
            if (now - feedStart >= 300_000_000L) transfer.feed();
            else transfer.off();
        } else {
            feedStart = 0;
            stopper.off();
            if (!spin && !gamepad1.right_bumper && gamepad1.left_bumper) transfer.on();
            else transfer.off();
        }

        telemetry.addLine("Turret PWM off | RT spin | RT + RB feed | LB alone collect");
        telemetry.addData("Feedback", second ? "motor_two" : "motor_one");
        telemetry.addData("motor_one / motor_two RPM", "%.0f / %.0f", one, two);
        telemetry.addData("Shooter", fault ? "Release RT. Check encoder, sign and target."
                : !spin ? "Off" : !verified ? "Checking encoder" : ready ? "Ready" : "Running");
        telemetry.addData("RPM / target / power", "%.0f / %.0f / %.3f", rpm, target, shooter.getPowerCmd());
        telemetry.addData("Intake RPM / target", "%.0f / %.0f", transfer.getIntakeRpm(), transfer.getIntakeTargetRpm());
        telemetry.addData("Feed RPM / target", "%.0f / %.0f", transfer.getFeedRpm(), transfer.getFeedTargetRpm());
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
        if (transfer != null) transfer.off();
        if (stopper != null) stopper.off();
    }
}
