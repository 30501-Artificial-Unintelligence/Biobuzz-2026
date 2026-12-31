package org.firstinspires.ftc.teamcode.TeleOps;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.utils.TurretTracking;
import org.firstinspires.ftc.teamcode.utils.TurretTracking.Target;

@TeleOp(name = "Drive + Turret Tracking", group = "Test")
public class DriveTurretTeleOp extends OpMode {
    private Follower follower;
    private TurretSubsystem turret;
    private TurretTracking tracking;
    private LynxModule expansion;
    private boolean blue = true, aiming, halted, limited;
    private boolean lastLeft, lastRight, lastA;
    private double forward, strafe, turn;
    private long previousLoop, nextPowerSample;
    private String status = "Homing";
    private enum Goal { AUTO, UPPER, LOWER }
    private Goal goal = Goal.AUTO;

    @Override public void init() {
        follower = Constants.create(hardwareMap);
        expansion = hardwareMap.tryGet(LynxModule.class, "Expansion Hub 2");
        turret = TurretSubsystem.withCalibratedHome(hardwareMap);
    }

    @Override public void init_loop() {
        if (gamepad1.dpad_up) blue = true;
        if (gamepad1.dpad_down) blue = false;
        if (gamepad1.a && !lastA) {
            goal = Goal.values()[(goal.ordinal() + 1) % Goal.values().length];
        }
        lastA = gamepad1.a;
        telemetry.addData("Up blue / down red", blue ? "BLUE" : "RED");
        telemetry.addData("A cycles goal", goal);
        telemetry.addLine("Start at (72, 72), facing +Y. Clear turret for CW homing.");
        telemetry.addData("Home switch", !turret.hasHomeSwitch() ? "MISSING"
                : turret.homeActive() ? "ACTIVE - move off switch before Start" : "Open");
        telemetry.update();
    }

    @Override public void start() {
        double x = blue ? 86 : 58;
        Target lower = new Target(x, 60), upper = new Target(x, 84);
        tracking = new TurretTracking(turret, goal == Goal.UPPER ? upper : lower,
                goal == Goal.LOWER ? lower : upper, 72);
        follower.setPose(new Pose(72, 72, Math.PI / 2));
        follower.update();
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        home();
    }

    private void home() {
        aiming = false;
        // The calibrated offset is for the entry edge, not an arbitrary active reading.
        if (turret.homeActive()) {
            halt("Switch active - clear before rehoming");
            return;
        }
        halted = false;
        status = "Homing";
        turret.requestHome();
    }

    private void halt(String reason) {
        tracking.stop();
        aiming = false;
        halted = true;
        status = reason;
    }

    @Override public void loop() {
        long now = System.nanoTime();
        double dt = previousLoop == 0 ? 0 : (now - previousLoop) * 1e-9;
        previousLoop = now;
        // Sample only the hub. PowerMonitor also requires intake and shooter motors.
        if (expansion != null && now >= nextPowerSample) {
            double watts = expansion.getInputVoltage(VoltageUnit.VOLTS)
                    * expansion.getCurrent(CurrentUnit.AMPS);
            if (watts > 160) limited = true;
            if (watts < 140) limited = false;
            nextPowerSample = now + 100_000_000L;
        }
        double scale = limited || expansion == null ? 0.6 : 1.0;
        double step = Math.min(dt, 0.05);
        forward = slew(forward, -gamepad1.left_stick_y, 2.5 * step);
        strafe = slew(strafe, -gamepad1.left_stick_x, 2.5 * step);
        turn = slew(turn, -gamepad1.right_stick_x, 3.0 * step);
        follower.manual(new DrivePowers(forward * scale, strafe * scale, turn * scale));
        follower.update();
        Pose pose = follower.pose();

        boolean left = gamepad1.dpad_left && !lastLeft;
        boolean right = gamepad1.dpad_right && !lastRight;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        if (gamepad1.b) halt("Stopped");
        else if (left) home();
        else if (right && !halted && turret.isHomed()) aiming = !aiming;

        if (!halted) {
            if (aiming) {
                tracking.update(pose.x(), pose.y(), pose.heading());
                if (!tracking.hasValidAim()) halt("Invalid pose or target distance");
            } else {
                turret.idleHomed();
            }
            if (!turret.getFault().isEmpty()) halt(turret.getFault());
            if (!halted) status = !turret.isHomed() ? turret.getState().name()
                    : aiming ? "Tracking" : "Ready";
        }

        telemetry.addLine("Right toggles tracking | Left rehomes | B stops turret");
        telemetry.addData("Turret", status);
        if (!turret.getWarning().isEmpty()) telemetry.addData("Warning", turret.getWarning());
        telemetry.addData("Pose (in, deg)", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        Target target = tracking.targetForY(pose.y());
        telemetry.addData("Goal", "%s %s (%.0f, %.0f)", blue ? "Blue" : "Red",
                goal, target.xInches, target.yInches);
        telemetry.addData("Raw ticks / wrapped deg", "%d / %.2f",
                turret.getTicks(), Math.IEEEremainder(turret.getAngleDegrees(), 360.0));
        telemetry.addData("Angle / power", "%.2f deg / %.3f", turret.getAngleDegrees(), turret.getPower());
        if (aiming) {
            telemetry.addData("Request / error (deg)", "%.2f / %.2f",
                    Math.toDegrees(tracking.getRequestedAngleRadians()), turret.getErrorDegrees());
            telemetry.addData("Aligned", tracking.isAligned());
        }
        telemetry.addData("Drive scale / loop", "%.1f / %.1f ms", scale, dt * 1000);
        if (expansion == null) telemetry.addLine("Expansion Hub 2 missing - drive capped");
        telemetry.update();
    }

    private static double slew(double current, double target, double step) {
        if (Math.abs(target) < 0.08) return 0;
        return current + Math.max(-step, Math.min(step, target - current));
    }

    @Override public void stop() {
        if (turret != null) turret.stop();
        if (follower != null) {
            follower.manual(new DrivePowers(0, 0, 0));
            follower.update();
        }
    }
}
