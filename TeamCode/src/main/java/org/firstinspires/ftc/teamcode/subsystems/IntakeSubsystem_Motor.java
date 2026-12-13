package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Configurable
public class IntakeSubsystem_Motor {
    public static final String INTAKE_NAME = "intakeMotor";
    public static final String FEED_NAME = "feedMotor";
    private static final double TICKS_PER_REV = 28.0;

    // Read on each on() call so Panels edits apply during TeleOp.
    public static double INTAKE_RPM = 6000.0;
    public static double FEED_RPM = 4000.0;

    private final DcMotorEx intakeMotor;
    private final DcMotorEx feedMotor;
    private double intakeTargetRpm;
    private double feedTargetRpm;
    public boolean isOn;

    public IntakeSubsystem_Motor(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        feedMotor = hardwareMap.get(DcMotorEx.class, FEED_NAME);
        configureMotor(intakeMotor);
        configureMotor(feedMotor);
        off();
    }

    private static void configureMotor(DcMotorEx motor) {
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setRpms(double intakeRpm, double feedRpm) {
        intakeTargetRpm = intakeRpm;
        feedTargetRpm = feedRpm;
        isOn = intakeRpm != 0.0 || feedRpm != 0.0;
        intakeMotor.setVelocity(intakeRpm * TICKS_PER_REV / 60.0);
        feedMotor.setVelocity(feedRpm * TICKS_PER_REV / 60.0);
    }

    public void on() {
        setRpms(INTAKE_RPM, FEED_RPM);
    }

    public void off() {
        setRpms(0.0, 0.0);
    }

    public void startIntake() {
        on();
    }

    public void stopIntake() {
        off();
    }

    public void reverseIntake() {
        setRpms(-Math.abs(isOn ? intakeTargetRpm : INTAKE_RPM),
                -Math.abs(isOn ? feedTargetRpm : FEED_RPM));
    }

    public double getIntakeRpm() {
        return intakeMotor.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public double getFeedRpm() {
        return feedMotor.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public double getIntakeTargetRpm() { return intakeTargetRpm; }
    public double getFeedTargetRpm() { return feedTargetRpm; }
}