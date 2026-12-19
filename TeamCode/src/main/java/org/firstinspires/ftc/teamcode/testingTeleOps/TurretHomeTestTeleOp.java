package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.TurretCalibration;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/** Passive reed measurement, with hold-to-run automatic homing on X. */
@Configurable
@TeleOp(name = "Turret Home Test", group = "Test")
public class TurretHomeTestTeleOp extends OpMode {
    private TurretSubsystem turret;
    private final Tracker tracker = new Tracker();
    private boolean inverted, previousA;
    private double minVolts = Double.POSITIVE_INFINITY;
    private double maxVolts = Double.NEGATIVE_INFINITY;

    @Override
    public void init() {
        turret = new TurretSubsystem(hardwareMap);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("PWM off. After Start, hold X to home CCW. Release to stop.");
        if (!turret.hasHomeSwitch()) missingSwitch();
        else telemetry.addData("Home active", turret.homeActive());
    }

    private void missingSwitch() {
        telemetry.addData("Check DIGITAL port", "turretHome must be a touch sensor or digital input");
    }

    @Override
    public void loop() {
        if (!turret.hasHomeSwitch()) {
            missingSwitch();
            return;
        }
        if (gamepad1.x) {
            tracker.clear();
            turret.trackHomed(0);
            telemetry.addLine("Release X to stop. Keep turret clear.");
            telemetry.addData("Auto home", "%s %s", turret.getState(), turret.getFault());
            telemetry.addData("Home active / power", "%b / %.3f", turret.homeActive(), turret.getPower());
            telemetry.addData("Angle / error deg", "%.2f / %.2f", turret.getAngleDegrees(), turret.getErrorDegrees());
            telemetry.addData("Forward settled", turret.isAligned());
            return;
        }
        turret.observe();
        boolean invert = TurretCalibration.INVERT_HOME_SWITCH;
        if ((gamepad1.a && !previousA) || invert != inverted) {
            tracker.clear();
            minVolts = Double.POSITIVE_INFINITY;
            maxVolts = Double.NEGATIVE_INFINITY;
        }
        // Continue raw monitoring after a fault. Never resume angle tracking on a stale turn count.
        double volts = turret.getVoltage();
        if (Double.isFinite(volts)) {
            minVolts = Math.min(minVolts, volts);
            maxVolts = Math.max(maxVolts, volts);
        }
        telemetry.addData("Live V / min / max", "%.4f / %.4f / %.4f", volts, minVolts, maxVolts);
        inverted = invert;
        previousA = gamepad1.a;
        boolean active = turret.homeActive();
        double angle = turret.getAngleDegrees();
        telemetry.addData("Home active / turret deg", "%b / %.2f", active, angle);
        if (turret.getState() == TurretSubsystem.State.FAULT || !Double.isFinite(angle)) {
            tracker.clear();
            telemetry.addData("Encoder", "%s %s", turret.getState(), turret.getFault());
            telemetry.addLine(turret.getState() == TurretSubsystem.State.FAULT
                    ? "PWM off. Raw volts still live. Restart facing forward."
                    : "Hold X to home, or start facing forward after Abs Encoder Test.");
            return;
        }
        tracker.sample(active, angle, System.nanoTime());
        telemetry.addLine("PWM off. Turn slowly by hand through switch, then back. A clears.");
        telemetry.addLine(tracker.status);
        display("Left CCW", tracker.left);
        display("Right CW", tracker.right);
        if (tracker.left != null && tracker.right != null) {
            double delta = wrap(tracker.left.center - tracker.right.center);
            telemetry.addData("Mean center / center gap (deg)", "%.2f / %.2f",
                    wrap(tracker.right.center + delta / 2), Math.abs(delta));
        }
    }

    private void display(String name, Band band) {
        if (band == null) return;
        telemetry.addData(name + " enter / exit (deg)", "%.2f / %.2f", wrap(band.enter), wrap(band.exit));
        telemetry.addData(name + " width / center (deg)", "%.2f / %.2f", band.width, wrap(band.center));
    }

    private static double wrap(double angle) { return Math.IEEEremainder(angle, 360.0); }

    static final class Band {
        final double enter, exit, center, width;
        Band(double entry, double end) {
            enter = entry;
            exit = end;
            center = (entry + end) / 2;
            width = Math.abs(end - entry);
        }
    }

    static final class Tracker {
        private static final long DEBOUNCE_NS = 25_000_000L;
        private boolean started, stable, raw, collecting;
        private long changed;
        private double last, edge, enter, low, high;
        Band left, right;
        String status = "Wait outside the switch window";

        void clear() {
            started = collecting = false;
            left = right = null;
        }

        void sample(boolean active, double angle, long now) {
            if (!started) {
                started = true;
                raw = stable = active;
                last = angle;
                status = active ? "Move fully outside first" : "Waiting for entry";
                return;
            }
            if (raw != active) {
                raw = active;
                changed = now;
                // Bracket the contact edge, not the later debounce confirmation.
                edge = (last + angle) / 2;
            }
            last = angle;
            if (collecting && active) {
                low = Math.min(low, angle);
                high = Math.max(high, angle);
            }
            if (raw == stable || now - changed < DEBOUNCE_NS) return;
            stable = raw;
            if (stable) {
                collecting = true;
                enter = edge;
                low = Math.min(enter, angle);
                high = Math.max(enter, angle);
                status = "Inside. Continue in the same direction until inactive";
            } else if (!collecting) {
                status = "Outside. Pass completely through the window";
            } else {
                collecting = false;
                Band band = new Band(enter, edge);
                if (band.width < 0.1 || low < Math.min(enter, edge) - 0.3
                        || high > Math.max(enter, edge) + 0.3) {
                    status = "Incomplete pass. Repeat slowly without reversing inside";
                } else if (band.width >= 180) {
                    status = "Wide window. Check INVERT_HOME_SWITCH and repeat";
                } else {
                    if (edge > enter) left = band;
                    else right = band;
                    status = left != null && right != null ? "Both passes captured"
                            : "Captured. Reverse through the same window";
                }
            }
        }
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
