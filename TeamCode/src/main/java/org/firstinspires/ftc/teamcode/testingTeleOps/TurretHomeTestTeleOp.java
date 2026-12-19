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
    private boolean inverted, previousA, previousX, blocked;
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
        if (!gamepad1.x) blocked = false;
        if (gamepad1.b) blocked = true;
        if (gamepad1.x && !blocked) {
            if (!previousX) turret.requestHome();
            previousX = true;
            tracker.clear();
            turret.trackHomed(0);
            telemetry.addLine("Release X to stop. Keep turret clear.");
            telemetry.addData("Auto home", "%s %s", turret.getState(), turret.getFault());
            telemetry.addData("Home active / power", "%b / %.3f", turret.homeActive(), turret.getPower());
            telemetry.addData("Angle / error deg", "%.2f / %.2f", turret.getAngleDegrees(), turret.getErrorDegrees());
            telemetry.addData("Forward settled", turret.isAligned());
            return;
        }
        if (previousX) turret.stop();
        previousX = false;
        turret.observe();
        boolean invert = TurretCalibration.INVERT_HOME_SWITCH;
        if ((gamepad1.a && !previousA) || invert != inverted) {
            tracker.clear();
            turret.zeroForTest();
        }
        telemetry.addData("Encoder ticks", turret.getTicks());
        inverted = invert;
        previousA = gamepad1.a;
        boolean active = turret.homeActive();
        double angle = turret.getAngleDegrees();
        telemetry.addData("Home active / turret deg", "%b / %.2f", active, angle);
        if (turret.getState() == TurretSubsystem.State.FAULT || !Double.isFinite(angle)) {
            tracker.clear();
            telemetry.addData("Encoder", "%s %s", turret.getState(), turret.getFault());
            telemetry.addLine("Face forward and press A to reset.");
            return;
        }
        tracker.sample(active, angle, turret.getTicks(), System.nanoTime());
        telemetry.addLine("PWM off. A resets. Pass reed twice slowly in ONE direction for gear test.");
        telemetry.addLine(tracker.status);
        telemetry.addData("Pinion configured", "%dT", TurretCalibration.PINION_TEETH);
        if (Double.isFinite(tracker.turnTicks)) {
            telemetry.addData("Ticks per turret turn", "%.1f", tracker.turnTicks);
            telemetry.addData("Pinion estimate", "%.2fT / %s", tracker.teeth, tracker.result());
        }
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
        // Unwrap the raw counter independently of the configured pinion and angle.
        private int previousTicks, direction;
        private long totalTicks;
        private double edgeTicks, entryTicks, previousEntry;
        double turnTicks = Double.NaN, teeth = Double.NaN;
        Band left, right;
        String status = "Wait outside the switch window";

        void clear() {
            started = collecting = false;
            left = right = null;
            direction = 0;
            turnTicks = teeth = Double.NaN;
        }

        String result() {
            if (Math.abs(teeth - 35) <= .25) return "35T";
            if (Math.abs(teeth - 36) <= .25) return "36T";
            return "Inconclusive. Repeat slowly";
        }

        private void recordPass(int sign) {
            // Two adjacent complete passes must cross the same edge in the same direction.
            if (direction == sign) {
                turnTicks = Math.abs(entryTicks - previousEntry);
                teeth = turnTicks > 0
                        ? (double) TurretCalibration.COUNTS_PER_REV * TurretCalibration.RING_TEETH / turnTicks
                        : Double.NaN;
                status = "Gear pass complete. Keep turning to repeat.";
            } else {
                turnTicks = teeth = Double.NaN;
                status = "Continue one full turn for gear, reverse for reed window.";
            }
            previousEntry = entryTicks;
            direction = sign;
        }

        void sample(boolean active, double angle, int ticks, long now) {
            if (!started) {
                started = true;
                previousTicks = ticks;
                totalTicks = 0;
                raw = stable = active;
                last = angle;
                status = active ? "Move fully outside first" : "Waiting for entry";
                return;
            }
            int delta = ticks - previousTicks; // signed rollover
            previousTicks = ticks;
            totalTicks += delta;
            if (raw != active) {
                edgeTicks = totalTicks - delta * .5;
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
                entryTicks = edgeTicks;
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
                    recordPass(edge > enter ? 1 : -1);
                    return;
                }
                direction = 0;
                turnTicks = teeth = Double.NaN;
            }
        }
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}

