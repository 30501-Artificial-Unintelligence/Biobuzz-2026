package org.firstinspires.ftc.teamcode.testingTeleOps;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.subsystems.TurretCalibration;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@TeleOp(name = "Abs Encoder Test", group = "Test")
public class AbsEncoderTestTeleOp extends OpMode {
    private AnalogInput encoder;
    private TurretCalibration calibration;
    private TurretSubsystem turret;
    private boolean previousA, previousB, previousX, previousY, previousLeft, previousRight;
    private boolean previousUp, previousDown, previousLB;
    private IndexAdvice advice;
    private double minVolts;
    private double maxVolts;
    private double previousAngle = Double.NaN;
    private double previousCenter = Double.NaN;
    private int previousSign;
    private long previousNs;
    private String status = "A saves the encoder zero for this test only.";

    /** A whole servo turn is invisible on the 24T encoder (two turns).
     * Use a visually aligned turret and its primary servo command instead. */
    static final class IndexAdvice {
        final double midpointError;
        final int turns;
        final double remainingError;

        IndexAdvice(double position, boolean facingBack, int servoSign) {
            double travel = Math.toDegrees(TurretCalibration.TURRET_TRAVEL_RAD) * servoSign;
            midpointError = Math.IEEEremainder((facingBack ? 180.0 : 0.0)
                    + (0.5 - position) * travel, 360.0);
            // 48/24 * 36/57 = 24/19. The 19 distinct phases are covered
            // by -9..+9 turns. Both external meshes together preserve direction.
            int best = 0;
            double error = midpointError;
            for (int n = 1; n <= 9 && Math.abs(error) > 10.0 + 1e-9; n++) {
                double shift = n * 360.0 * TurretCalibration.TURRET_PER_SERVO;
                double ccw = Math.IEEEremainder(midpointError + shift, 360.0);
                double cw = Math.IEEEremainder(midpointError - shift, 360.0);
                best = Math.abs(ccw) <= Math.abs(cw) ? n : -n;
                error = best > 0 ? ccw : cw;
            }
            turns = best;
            remainingError = error;
        }
    }

    @Override
    public void init() {
        encoder = hardwareMap.get(AnalogInput.class, TurretCalibration.ENCODER_NAME);
        calibration = new TurretCalibration(hardwareMap);
        telemetry.addLine("Passive until X. X commands both servos to SERVO_CENTER.");
    }

    @Override
    public void start() {
        minVolts = Double.POSITIVE_INFINITY;
        maxVolts = Double.NEGATIVE_INFINITY;
        previousB = gamepad1.b;
        previousA = gamepad1.a;
        previousX = gamepad1.x;
        previousY = gamepad1.y;
        previousLeft = gamepad1.dpad_left;
        previousRight = gamepad1.dpad_right;
        previousUp = gamepad1.dpad_up;
        previousDown = gamepad1.dpad_down;
        previousLB = gamepad1.left_bumper;
        advice = null;
    }

    @Override
    public void loop() {
        boolean goToCenter = gamepad1.x && !previousX;
        if (goToCenter) {
            if (turret == null) turret = new TurretSubsystem(hardwareMap);
            turret.setTuningPosition(TurretCalibration.SERVO_CENTER);
        }
        if (turret != null) {
            double step = gamepad1.right_bumper ? 0.010 : 0.001;
            int delta = (gamepad1.dpad_right && !previousRight ? 1 : 0)
                    - (gamepad1.dpad_left && !previousLeft ? 1 : 0);
            if (gamepad1.left_bumper && !previousLB) {
                turret.setTuningPosition(0.5);
            } else if (delta != 0) {
                turret.setTuningPosition(turret.getCommandedPosition() + delta * step);
            } else if (!goToCenter) {
                boolean save = gamepad1.y && !previousY && !gamepad1.dpad_down;
                boolean forward = gamepad1.dpad_up && !previousUp;
                boolean backward = gamepad1.dpad_down && !previousDown;
                if (save || forward || backward) {
                    advice = new IndexAdvice(turret.getCommandedPosition(), backward,
                            TurretCalibration.SERVO_SIGN);
                }
                if (save) {
                    status = calibration.saveServoCenter(turret.getCommandedPosition())
                            ? "Servo center saved on Hub for future power cycles."
                            : "Center save failed. Use a position strictly between 0 and 1.";
                }
            }
            // Refresh the held position only after X has enabled the servos.
            turret.refreshTuningPreload();
            telemetry.addData("Servo preload (0..0.020)", "%.4f", turret.getAppliedPreload());
            telemetry.addData("Servo command (record this)", "%.4f", turret.getCommandedPosition());
            telemetry.addLine("Left/right step 0.001 (RB 0.010). LB goes to 0.500.");
            telemetry.addLine("Align, then tap Up = forward or Down = backward to calculate.");
            telemetry.addLine("Y saves actual forward on Hub. Up/Down only calculate.");
            if (advice != null) {
                telemetry.addData("Est. error at 0.500 (+CCW)", "%+.1f deg", advice.midpointError);
                telemetry.addData("Full servo shaft turns (top view)", "%d %s", Math.abs(advice.turns),
                        advice.turns == 0 ? "(within 10 deg)" : advice.turns > 0 ? "CCW" : "CW");
                telemetry.addData("Est. after at 0.500 (+CCW)", "%+.1f deg", advice.remainingError);
            }
        } else {
            telemetry.addLine("Passive. Tap X to command both servos to SERVO_CENTER.");
        }
        previousX = gamepad1.x;
        previousY = gamepad1.y;
        previousLeft = gamepad1.dpad_left;
        previousRight = gamepad1.dpad_right;
        previousUp = gamepad1.dpad_up;
        previousDown = gamepad1.dpad_down;
        previousLB = gamepad1.left_bumper;
        telemetry.addData("SERVO_CENTER", "%.4f", TurretCalibration.SERVO_CENTER);

        double volts = encoder.getVoltage();
        if (gamepad1.b && !previousB) {
            minVolts = Double.POSITIVE_INFINITY;
            maxVolts = Double.NEGATIVE_INFINITY;
        }
        previousB = gamepad1.b;
        // Record raw samples independently of the calibrated angle scale.
        // The shaft wraps, so these extrema are not the physical turret stops.
        if (Double.isFinite(volts) && volts >= 0.0) {
            minVolts = Math.min(minVolts, volts);
            maxVolts = Math.max(maxVolts, volts);
        }
        if (minVolts <= maxVolts) {
            telemetry.addData("Min / max (V)", "%.4f / %.4f", minVolts, maxVolts);
            telemetry.addData("Span (V)", "%.4f", maxVolts - minVolts);
        } else {
            telemetry.addLine("Waiting for a valid voltage sample.");
        }
        telemetry.addLine("B resets the voltage range.");
        if (gamepad1.a && !previousA) {
            if (TurretCalibration.validVoltage(volts)) {
                calibration.saveForward(volts);
                status = "Test encoder zero saved on Hub. Tap A to replace.";
            } else {
                status = "Invalid reading. Zero unchanged.";
            }
        }
        previousA = gamepad1.a;

        double center = calibration.centerVolts();
        int sign = TurretCalibration.ENCODER_SIGN;
        long now = System.nanoTime();
        if (center != previousCenter || sign != previousSign
                || (now - previousNs) * 1e-9 > TurretCalibration.MAX_SAMPLE_GAP_S) {
            previousAngle = Double.NaN;
        }
        previousCenter = center;
        previousSign = sign;
        previousNs = now;

        double principal = TurretCalibration.angleRadians(volts, center, sign);
        boolean ambiguous = !Double.isFinite(previousAngle) && TurretCalibration.ambiguous(principal);
        double radians = ambiguous ? Double.NaN : TurretCalibration.unwrap(principal, previousAngle);
        previousAngle = radians;
        telemetry.addLine(status);
        telemetry.addData("Raw encoder", "%.4f V / %.2f deg", volts,
                (volts - TurretCalibration.ENCODER_MIN_VOLTS) * 360.0 / TurretCalibration.ENCODER_SPAN_VOLTS);
        telemetry.addData("Forward zero (V)", center);
        telemetry.addData("Zero source", TurretCalibration.CENTER_VOLTS_OVERRIDE < 0 ? "Hub" : "Panels");
        if (ambiguous) {
            telemetry.addLine("Turn unknown. Move turret near forward to resolve.");
        } else if (Double.isFinite(radians)) {
            telemetry.addData("Turret angle (CCW positive)", "%.2f deg", Math.toDegrees(radians));
            telemetry.addLine("If CCW reads negative, flip ENCODER_SIGN in Panels.");
        } else {
            telemetry.addLine("Check voltage, forward zero and ENCODER_SIGN (+1 or -1).");
        }
    }
}
