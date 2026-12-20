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
    public static volatile double HOME_TEST_TARGET_DEG = 0;
    private TurretSubsystem turret;
    private final Tracker tracker = new Tracker();
    private boolean forwardSet, previousA, previousX, blocked;
    private int forwardTicks;
    private boolean previousY, savedForMatch;
    @Override
    public void init() {
        turret = TurretSubsystem.withCalibratedHome(hardwareMap);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("PWM off. After Start, face forward and tap A for zero.");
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
        boolean save = gamepad1.y && !previousY;
        previousY = gamepad1.y;
        if (savedForMatch && (gamepad1.a || gamepad1.b)) {
            TurretSubsystem.clearSavedHome();
            savedForMatch = false;
        }
        if (savedForMatch) {
            telemetry.addLine("Saved. Stop and start Red Lower or TeleOp within 2 min of Y.");
            telemetry.addLine("PWM off. B cancels. A resets.");
            return;
        }
        boolean reset = gamepad1.a && !previousA;
        previousA = gamepad1.a;
        if (!gamepad1.x) blocked = false;
        if (gamepad1.b || gamepad1.a || !forwardSet) blocked = true;

        if (reset) {
            // Only a new A press can define forward. Never reset the shared motor port.
            turret.zeroForTest();
            forwardTicks = turret.getTicks();
            tracker.clear();
            forwardSet = true;
            previousX = false;
        }
        if (forwardSet && gamepad1.x && !blocked) {
            if (!previousX) turret.requestHome();
            previousX = true;
            tracker.clear();
            double target = HOME_TEST_TARGET_DEG;
            turret.trackHomed(Math.toRadians(target));
            double fromA = (turret.getTicks()-forwardTicks)*TurretCalibration.degreesPerTick();
            telemetry.addData("Target / angle from A", "%.2f / %.2f",target,wrap(fromA));
            if (turret.isHomed()) telemetry.addData("Reference error vs A (deg)", "%.2f",
                    wrap(turret.getAngleDegrees()-fromA));
            telemetry.addLine("Release X to stop. Keep turret clear.");
            telemetry.addData("Auto home", "%s %s", turret.getState(), turret.getFault());
            if (!turret.getWarning().isEmpty()) telemetry.addData("Warning",turret.getWarning());
            telemetry.addData("Home active / power", "%b / %.3f", turret.homeActive(), turret.getPower());
            telemetry.addData("Angle / error deg", "%.2f / %.2f", turret.getAngleDegrees(), turret.getErrorDegrees());
            telemetry.addData("CW coast after reed (deg)", "%.2f", turret.getHomeCoastDegrees());
            telemetry.addData("Target settled", turret.isAligned());
            if (target == 0 && turret.isHomed() && turret.isAligned() && !turret.homeActive()
                    && Math.abs(wrap(turret.getAngleDegrees())) <= 3 && Math.abs(wrap(fromA)) <= 3) {
                telemetry.addLine("Hold X and tap Y to save forward for the match.");
                if (save) {
                    turret.stopAuto();
                    savedForMatch = true;
                    previousX = forwardSet = false;
                    blocked = true;
                }
            } else if (turret.isAligned()) {
                telemetry.addLine("Save requires 0 target, within 3 deg of A and switch clear.");
            }
            return;
        }
        if (previousX) {
            // Automatic homing uses a separate reed reference. Require a fresh
            // manual zero before collecting another passive data set.
            turret.stop();
            previousX = false;
            forwardSet = false;
        }
        if (!forwardSet) {
            telemetry.addLine("PWM off. Face turret forward and tap A to set 0 deg.");
            telemetry.addData("Home active", turret.homeActive());
            return;
        }
        turret.observe();
        telemetry.addData("Ticks from A / raw", "%d / %d", turret.getTicks()-forwardTicks, turret.getTicks());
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
        telemetry.addLine("PWM off. A sets forward. Turn slowly in ONE direction. X starts CW search at HOME_POWER.");
        telemetry.addLine(tracker.status);
        telemetry.addData("CW power / entry", "%.2f / %.2f", TurretCalibration.HOME_POWER,
                TurretCalibration.HOME_CW_ENTRY_DEG);
        telemetry.addData("Pinion configured", "%dT", TurretCalibration.PINION_TEETH);
        telemetry.addData("Extra reed passes ignored", tracker.ignored);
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
        int ignored;
        private long totalTicks;
        private double edgeTicks, entryTicks, previousEntry;
        double turnTicks = Double.NaN, teeth = Double.NaN;
        Band left, right;
        String status = "Wait outside the switch window";

        void clear() {
            started = collecting = false;
            status = "Waiting for first entry";
            ignored = 0;
            left = right = null;
            direction = 0;
            turnTicks = teeth = Double.NaN;
        }

        String result() {
            if (Math.abs(teeth - 35) <= .25) return "35T";
            if (Math.abs(teeth - 36) <= .25) return "36T";
            return "Inconclusive. Repeat slowly";
        }

        private void recordPass(Band band) {
            int sign = band.exit > band.enter ? 1 : -1;
            double numerator = (double) TurretCalibration.COUNTS_PER_REV * TurretCalibration.RING_TEETH;
            double span = Math.abs(entryTicks - previousEntry);
            if (direction == sign && span < .90 * numerator / 36) {
                // A second reed window can follow the first by only ~108 ticks.
                // Keep the first edge, its band and the last completed measurement.
                ignored++;
                status = "Extra pass ignored. Continue in the same direction.";
                return;
            }
            if (sign > 0) left = band;
            else right = band;
            if (direction != sign || span > 1.10 * numerator / 35) {
                turnTicks = teeth = Double.NaN;
                status = direction == sign ? "Missed turn. New start captured. Continue."
                        : "Continue one full turn for gear, reverse for reed window.";
            } else {
                turnTicks = span;
                teeth = numerator / span;
                status = "Gear pass complete. Keep turning to repeat.";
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
                    recordPass(band);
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

