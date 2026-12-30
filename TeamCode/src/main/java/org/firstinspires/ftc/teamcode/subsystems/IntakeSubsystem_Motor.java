package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DigitalChannel;

@Configurable
public class IntakeSubsystem_Motor {
    public static final String INTAKE_NAME = "intakeMotor";
    public static final String FEED_NAME = "feedMotor";
    private static final double TICKS_PER_REV = 28.0;

    // DECODE Brushland pin 0, active high in the configured 0–25 mm window.
    public static final String BALL_SENSOR_NAME = "slot1Present";
    public static volatile boolean BALL_STOP_ENABLED = true;
    public static volatile double BALL_STOP_DELAY_SEC = 2.0;

    // Shared by collection and the motor-free sensor test. Each owns its own timer.
    public static final class BallStopTimer {
        private boolean timing;
        private long since;
        private double seconds;

        public void reset() {
            timing = false;
            seconds = 0;
        }

        public boolean update(boolean present) {
            if (!present || !BALL_STOP_ENABLED) {
                reset();
                return false;
            }
            long now = System.nanoTime();
            if (!timing) {
                since = now;
                timing = true;
            }
            seconds = (now - since) / 1e9;
            double delay = BALL_STOP_DELAY_SEC;
            return seconds >= (Double.isFinite(delay) ? Math.max(0, delay) : 2.0);
        }

        public double seconds() { return seconds; }
    }

    public static double COLLECT_INTAKE_RPM = 6000.0;
    public static volatile double COLLECT_FEED_POWER = 0.30;
    public static double SHOOT_INTAKE_RPM = 4000.0;
    public static double SHOOT_FEED_RPM = 4000.0;

    private final DcMotorEx intakeMotor;
    private final DcMotorEx feedMotor;
    private final DigitalChannel ballSensor;
    private final BallStopTimer ballTimer = new BallStopTimer();
    private boolean collecting, ballPresent, paused;
    private double feedPower;
    private double intakeTargetRpm;
    private double feedTargetRpm;
    public boolean isOn;

    public IntakeSubsystem_Motor(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        feedMotor = hardwareMap.get(DcMotorEx.class, FEED_NAME);
        ballSensor = hardwareMap.tryGet(DigitalChannel.class, BALL_SENSOR_NAME);
        if (ballSensor != null) ballSensor.setMode(DigitalChannel.Mode.INPUT);
        configureMotor(intakeMotor);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        configureMotor(feedMotor);
        feedMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        off();
    }

    private static void configureMotor(DcMotorEx motor) {
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    private void setIntakeRpm(double rpm) {
        intakeTargetRpm = rpm;
        intakeMotor.setVelocity(rpm * TICKS_PER_REV / 60.0);
    }

    // Zero before switching so the hub cannot reuse the previous mode's command.
    private void setCollecting(boolean enabled) {
        if (collecting == enabled) return;
        feedMotor.setPower(0);
        feedMotor.setMode(enabled ? DcMotor.RunMode.RUN_WITHOUT_ENCODER
                                  : DcMotor.RunMode.RUN_USING_ENCODER);
        collecting = enabled;
        ballTimer.reset();
        paused = false;
    }

    public void setRpms(double intakeRpm, double feedRpm) {
        setCollecting(false);
        feedPower = 0;
        feedTargetRpm = feedRpm;
        isOn = intakeRpm != 0.0 || feedRpm != 0.0;
        setIntakeRpm(intakeRpm);
        feedMotor.setVelocity(feedRpm * TICKS_PER_REV / 60.0);
    }

    public void on() {
        collectWithLoadedIntake(0.0);
    }

    // TeleOp calls this each loop. Keep collection active so the sensor timer
    // stays latched while blocked and normal collection resumes when clear.
    public void collectWithLoadedIntake(double loadedRpm) {
        collectWithLoadedIntake(loadedRpm, false);
    }

    public void collectWithLoadedIntake(double loadedRpm, boolean forceLoaded) {
        setCollecting(true);
        updateCollection(loadedRpm, forceLoaded);
    }

    // Autos issue startIntake once, so keep evaluating the sensor between path steps.
    public void updateCollection() {
        updateCollection(0.0, false);
    }

    private void updateCollection(double loadedRpm, boolean forceLoaded) {
        if (!collecting) return;
        ballPresent = ballSensor != null && ballSensor.getState();
        // Continue timing even during a manual hold so handing back to the sensor
        // cannot restart the rollers for another delay while the slot stays full.
        boolean sensorLoaded = ballTimer.update(ballPresent);
        paused = forceLoaded || sensorLoaded;
        double rpm = paused ? loadedRpm : COLLECT_INTAKE_RPM;
        double power = paused ? 0 : COLLECT_FEED_POWER;
        power = Double.isFinite(power) ? Math.max(0, Math.min(1, power)) : 0;
        if (rpm != intakeTargetRpm) setIntakeRpm(rpm);
        if (power != feedPower) feedMotor.setPower(power);
        feedPower = power;
        feedTargetRpm = 0;
        isOn = rpm != 0 || power != 0;
    }

    public String ballStatus() {
        if (ballSensor == null) return "slot1Present missing - auto stop unavailable";
        boolean present = collecting ? ballPresent : ballSensor.getState();
        return (present ? "PRESENT" : "CLEAR") + (!BALL_STOP_ENABLED ? " (bypassed)"
                : paused ? (intakeTargetRpm == 0 ? " (intake and transfer paused)" : " (feed paused)")
                : collecting && present ? " (timing)" : "");
    }

    public boolean isLoaded() { return collecting && paused; }
    public boolean isCollecting() { return collecting; }
    public double getFeedPower() { return feedPower; }

    public void feed() {
        setRpms(SHOOT_INTAKE_RPM, SHOOT_FEED_RPM);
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
        if (collecting || !isOn) {
            setRpms(-Math.abs(COLLECT_INTAKE_RPM), -1800.0);
        } else {
            setRpms(-Math.abs(intakeTargetRpm), -Math.abs(feedTargetRpm));
        }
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