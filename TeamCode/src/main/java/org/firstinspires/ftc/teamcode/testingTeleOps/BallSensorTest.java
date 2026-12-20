package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DigitalChannel;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem_Motor.BallStopTimer;

import static org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem_Motor.BALL_SENSOR_NAME;
import static org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem_Motor.BALL_STOP_DELAY_SEC;

/** Read the Brushland outputs without initializing motors or programming thresholds. */
@TeleOp(name = "Ball Sensor Test", group = "Test")
public class BallSensorTest extends OpMode {
    private final BallStopTimer ballTimer = new BallStopTimer();
    private DigitalChannel presence, green;
    private boolean previousA, previousState, sampled;
    private int rises, falls;

    private DigitalChannel input(String name) {
        DigitalChannel pin = hardwareMap.tryGet(DigitalChannel.class, name);
        if (pin != null) pin.setMode(DigitalChannel.Mode.INPUT);
        return pin;
    }

    @Override public void init() {
        presence = input(BALL_SENSOR_NAME);
        green = input("slot1Green");
        ballTimer.reset();
        sampled = previousA = false;
        rises = falls = 0;
    }

    @Override public void init_loop() { display(); }
    @Override public void loop() { display(); }

    private void display() {
        if (presence == null) {
            telemetry.addData("Ball", "UNKNOWN - missing Digital Device " + BALL_SENSOR_NAME);
        } else {
            boolean present = presence.getState();
            if (gamepad1.a && !previousA) {
                ballTimer.reset();
                rises = falls = 0;
            } else if (sampled && present != previousState) {
                if (present) rises++;
                else falls++;
            }
            previousA = gamepad1.a;
            sampled = true;
            previousState = present;
            telemetry.addData("Ball", present ? "PRESENT" : "CLEAR");
            telemetry.addData(BALL_SENSOR_NAME + " raw", present);
            boolean pause = ballTimer.update(present);
            telemetry.addData("Held / delay (s)", "%.2f / %.2f", ballTimer.seconds(), BALL_STOP_DELAY_SEC);
            telemetry.addData("Collection would pause", pause);
            telemetry.addData("Detections / releases", "%d / %d", rises, falls);
        }
        telemetry.addData("slot1Green raw", green == null ? "optional, unmapped"
                : Boolean.toString(green.getState()));
        telemetry.addLine("Insert and remove a ball. A resets timer and counts. Motors off.");
    }

    @Override public void stop() { }
}
