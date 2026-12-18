package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.TouchSensor;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/** Passive switch check. A position-servo sweep would spin CR servos continuously. */
@Configurable
@TeleOp(name = "Turret Home Test", group = "Test")
public class TurretHomeTestTeleOp extends OpMode {
    public static String SENSOR_NAME = "turretHome";
    public static boolean INVERT_SWITCH = false;
    private TouchSensor sensor;
    private TurretSubsystem turret;

    @Override
    public void init() {
        turret = new TurretSubsystem(hardwareMap);
        sensor = hardwareMap.get(TouchSensor.class, SENSOR_NAME);
    }

    @Override
    public void init_loop() { display(); }

    @Override
    public void loop() { display(); }

    private void display() {
        turret.observe();
        telemetry.addLine("PWM off. Move by hand. Save physical forward in Abs Encoder Test.");
        telemetry.addData("Home active", sensor.isPressed() != INVERT_SWITCH);
        telemetry.addData("Encoder V / angle deg", "%.3f / %.2f", turret.getVoltage(), turret.getAngleDegrees());
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
