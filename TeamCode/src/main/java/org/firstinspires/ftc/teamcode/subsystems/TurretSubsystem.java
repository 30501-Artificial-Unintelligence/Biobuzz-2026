package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Two positional SWYFT servos drive a bounded turret. Angles are robot-relative
 * radians, positive CCW from forward. Feedback determines readiness and motion
 * state. The servo command itself uses the calibrated linear position mapping.
 */
public final class TurretSubsystem {
    public enum State {
        DISABLED,       // Read feedback, but do not send new servo commands.
        CENTERING,      // Resolve an ambiguous encoder turn before tracking.
        TRACKING,       // Follow the selected mechanically reachable target.
        BOUNDARY_HOLD,  // Rear gap or hysteresis band. No feed.
        UNWINDING,      // Crossing through the front to reach the other side.
        SENSOR_FAULT   // A reading failed the voltage or mechanical-range checks.
    }

    /** Set these BEFORE constructing Turret. Values are copied, not updated live. */
    public static final class Config {
        public double servoCenterPosition = TurretCalibration.SERVO_CENTER;
        public int servoSign = TurretCalibration.SERVO_SIGN;
        public boolean reverseSecondServo = TurretCalibration.REVERSE_SECOND_SERVO;
        public int encoderSign = TurretCalibration.ENCODER_SIGN;
        public double encoderCenterVolts = Double.NaN;
        // Nominal travel is +/-170.526 degrees. Leave a small endpoint margin.
        public double minAngleDeg = -170.0;
        public double maxAngleDeg = 170.0;
        // Target must pass this far beyond the boundary to trigger an unwind.
        public double boundaryHysteresisDeg = 3.0;
        // Maximum immediate position error permitted by readyToLaunch().
        public double alignmentToleranceDeg = 2.0;
        // Larger time smooths velocity more but adds delay. Zero means no smoothing.
        public double velocityFilterSeconds = 0.05;
    }

    private final ServoImplEx servo;
    private final ServoImplEx servo2;
    private final boolean reverseSecondServo;
    private final AnalogInput encoder;
    private static final double TURRET_RADIANS_PER_POSITION = Math.toRadians(
            TurretCalibration.SERVO_TRAVEL_DEG * TurretCalibration.TURRET_PER_SERVO);
    private final double servoCenterPosition;
    private final double encoderCenterVolts;
    private final double minAngleRadians;
    private final double maxAngleRadians;
    private final double boundaryHysteresisRadians;
    private final double alignmentToleranceRadians;
    private final double velocityFilterSeconds;
    private final int servoSign;
    private final int encoderSign;
    private State state = State.DISABLED;
    private boolean enabled;
    private boolean hasSample;     // At least one valid encoder reading is available.
    private boolean hasTarget;     // A target has been selected since the last stop.
    private double angle;          // Measured physical turret angle.
    private double velocity;       // Filtered measured turret angular velocity.
    private double target;         // Selected physical target inside mechanical limits.
    private double requested;      // Desired direction, normalized to [-pi, pi).
    private double voltage;
    private double lastTime = Double.NaN; // Unset until the first update.
    private boolean aligned;
    private static final double TAU = 2.0 * Math.PI; // One full revolution in radians.

    public TurretSubsystem(HardwareMap hardwareMap, Config c) {
        servo = hardwareMap.get(ServoImplEx.class, "turretServo");
        servo2 = hardwareMap.get(ServoImplEx.class, "turretServo2");
        encoder = hardwareMap.get(AnalogInput.class, TurretCalibration.ENCODER_NAME);
        reverseSecondServo = c.reverseSecondServo;
        servoCenterPosition = c.servoCenterPosition;
        encoderCenterVolts = c.encoderCenterVolts;
        servoSign = c.servoSign;
        encoderSign = c.encoderSign;
        // A center trim reduces available travel on one side. Intersect the
        // mechanical limits with the angles reachable at the PWM endpoints.
        double atZero = -servoSign * servoCenterPosition * TURRET_RADIANS_PER_POSITION;
        double atOne = servoSign * (1.0 - servoCenterPosition) * TURRET_RADIANS_PER_POSITION;
        minAngleRadians = Math.max(Math.toRadians(c.minAngleDeg), Math.min(atZero, atOne));
        maxAngleRadians = Math.min(Math.toRadians(c.maxAngleDeg), Math.max(atZero, atOne));
        boundaryHysteresisRadians = Math.toRadians(c.boundaryHysteresisDeg);
        alignmentToleranceRadians = Math.toRadians(c.alignmentToleranceDeg);
        velocityFilterSeconds = c.velocityFilterSeconds;
        // Check calibration once at construction, before any servo command.
        validateConfiguration();
        // SWYFT factory 270-degree travel uses the full 500-2500 us signal.
        PwmControl.PwmRange range = new PwmControl.PwmRange(500, 2500);
        servo.setPwmRange(range);
        servo2.setPwmRange(range);
    }

    /**
     * These checks protect assumptions used by the angle conversion and wrapping.
     * A failed check gives a specific explanation on the Driver Station.
     */
    private void validateConfiguration() {
        // NaN means "not a number". We use it for an unset encoder center.
        // Infinity is also invalid: neither can describe a physical calibration.
        requireFinite("servoCenterPosition", servoCenterPosition);
        requireFinite("encoderCenterVolts (measure with turret centered)", encoderCenterVolts);
        requireFinite("minAngleDeg", minAngleRadians);
        requireFinite("maxAngleDeg", maxAngleRadians);
        requireFinite("boundaryHysteresisDeg", boundaryHysteresisRadians);
        requireFinite("alignmentToleranceDeg", alignmentToleranceRadians);
        requireFinite("velocityFilterSeconds", velocityFilterSeconds);

        validateDirections();
        validateEncoderCalibration();
        validateMechanicalLimits();
        validateTuning();
    }

    private void validateDirections() {
        if (servoSign != 1 && servoSign != -1) {
            throw new IllegalArgumentException("servoSign must be +1 or -1");
        }
        if (encoderSign != 1 && encoderSign != -1) {
            throw new IllegalArgumentException("encoderSign must be +1 or -1");
        }
    }

    private void validateEncoderCalibration() {
        if (!TurretCalibration.validVoltage(encoderCenterVolts)) {
            throw new IllegalArgumentException("Set forward zero in Abs Encoder Test");
        }
    }

    private void validateMechanicalLimits() {
        // Zero represents the centered turret. Both sides must have some travel.
        if (minAngleRadians >= 0 || maxAngleRadians <= 0) {
            throw new IllegalArgumentException(
                    "minAngleDeg must be negative and maxAngleDeg must be positive");
        }

        if (minAngleRadians < Math.toRadians(-170.0) || maxAngleRadians > Math.toRadians(170.0)) {
            throw new IllegalArgumentException("Turret travel must stay within +/-170 degrees");
        }
    }

    private void validateTuning() {
        if (boundaryHysteresisRadians <= 0) {
            throw new IllegalArgumentException("boundaryHysteresisDeg must be positive");
        }
        if (alignmentToleranceRadians <= 0) {
            throw new IllegalArgumentException("alignmentToleranceDeg must be positive");
        }
        // Keep the boundary hold region larger than the allowed aiming error.
        if (boundaryHysteresisRadians <= alignmentToleranceRadians) {
            throw new IllegalArgumentException(
                    "boundaryHysteresisDeg must exceed alignmentToleranceDeg");
        }
        // Zero disables smoothing; negative filter time has no physical meaning.
        if (velocityFilterSeconds < 0) {
            throw new IllegalArgumentException("velocityFilterSeconds cannot be negative");
        }
    }

    private static void requireFinite(String name, double value) {
        if (!finite(value)) {
            throw new IllegalArgumentException(name + " must be set to a finite number");
        }
    }

    /** Direction request: equivalent angles differing by 2*pi are allowed. */
    public void setTargetAngleRadians(double radians) {
        if (!finite(radians)) {
            throw new IllegalArgumentException("Nonfinite target");
        }
        requested = wrap(radians);
        enabled = true;
        // A new request must be processed by update before feed is permitted.
        aligned = false;
    }

    public void update() {
        update(System.nanoTime() * 1e-9);
    }

    /** Explicit monotonic time overload for deterministic tests. */
    public void update(double nowSeconds) {
        if (!finite(nowSeconds) || (finite(lastTime) && nowSeconds <= lastTime)) {
            throw new IllegalArgumentException("Time must increase");
        }
        double dt = finite(lastTime) ? nowSeconds - lastTime : 0;
        lastTime = nowSeconds;
        voltage = encoder.getVoltage();
        double principal = TurretCalibration.angleRadians(voltage, encoderCenterVolts, encoderSign);
        if (!finite(principal)) {
            fault();
            return;
        }
        // The shaft travels 1.5 turns. After startup or a long gap we cannot
        // distinguish e.g. +150 deg from -77.37 deg without a reference.
        if (dt > TurretCalibration.MAX_SAMPLE_GAP_S) hasSample = false;
        if (!hasSample && TurretCalibration.ambiguous(principal)) {
            aligned = false;
            hasTarget = enabled;
            state = enabled ? State.CENTERING : State.DISABLED;
            if (enabled) {
                target = 0.0;
                commandServos(target);
            }
            return;
        }
        double measured = TurretCalibration.unwrap(principal, hasSample ? angle : Double.NaN);
        if (measured < minAngleRadians - alignmentToleranceRadians || measured > maxAngleRadians + alignmentToleranceRadians) {
            fault();
            return;
        }
        if (hasSample && dt > 0) {
            // Do NOT wrap turret displacement: this is a bounded mechanism.
            double rawVelocity = (measured - angle) / dt;
            // A first-order low-pass filter blends the old estimate with the new one.
            double newSampleWeight = dt / (velocityFilterSeconds + dt);
            velocity += newSampleWeight * (rawVelocity - velocity);
        } else {
            velocity = 0;
        }
        angle = measured;
        hasSample = true;
        if (!enabled) {
            state = State.DISABLED;
            aligned = false;
            return;
        }

        // The rear sector is unreachable. Stay on the current side through
        // +/-180 noise, then require re-entry beyond the opposite edge before
        // sweeping across the front. Never report alignment at a clipped target.
        double reference = hasTarget ? target : angle;
        boolean opposite = hasTarget && Math.abs(requested - reference) > Math.PI;
        boolean inGap = requested < minAngleRadians || requested > maxAngleRadians;
        boolean atOppositeEdge = opposite && (requested < minAngleRadians + boundaryHysteresisRadians
                || requested > maxAngleRadians - boundaryHysteresisRadians);
        boolean holding = inGap || atOppositeEdge;
        if (holding) {
            boolean holdLeft = Math.abs(reference) < 1e-9 ? requested > 0 : reference > 0;
            target = holdLeft ? maxAngleRadians : minAngleRadians;
        } else {
            target = requested;
        }
        hasTarget = true;

        // A bounded turret cannot take the circular shortcut through the gap.
        double error = Math.abs(target - angle);
        boolean reached = error <= alignmentToleranceRadians;
        boolean unwinding = error > Math.PI || (state == State.UNWINDING && !reached);
        state = holding ? State.BOUNDARY_HOLD : unwinding ? State.UNWINDING : State.TRACKING;
        aligned = state == State.TRACKING && reached;

        commandServos(target);
    }

    private void commandServos(double radians) {
        double position = positionFor(radians);
        servo.setPosition(position);
        servo2.setPosition(reverseSecondServo ? 1.0 - position : position);
    }

    /** Stop issuing commands. The positional servo may still move to/hold its last command. */
    public void stop() {
        enabled = false;
        hasTarget = false;
        state = State.DISABLED;
        resetAlignment();
    }

    /** Immediate measured-angle check after update(); no dwell timer. */
    public boolean readyToLaunch() {
        return aligned && state == State.TRACKING;
    }
    public boolean atTarget() {
        return readyToLaunch();
    }
    public boolean isUnwinding() {
        return state == State.UNWINDING;
    }
    public State getState() {
        return state;
    }
    public double getAngleRadians() {
        return hasSample ? angle : Double.NaN;
    }
    public double getAngularVelocityRadiansPerSecond() {
        return hasSample ? velocity : Double.NaN;
    }
    public double getTargetAngleRadians() {
        return hasTarget ? target : Double.NaN;
    }
    public double getEncoderVoltage() {
        return voltage;
    }
    public double getErrorRadians() {
        return hasTarget && hasSample ? target - angle : Double.NaN;
    }

    // Linear calibration; no external PID correction is applied to this command.
    private double positionFor(double radians) {
        double position = servoCenterPosition + servoSign * radians / TURRET_RADIANS_PER_POSITION;
        return Math.max(0.0, Math.min(1.0, position));
    }
    private void resetAlignment() {
        aligned = false;
    }
    private void fault() {
        // Stop new writes and invalidate feedback. A subsequent setTarget call can
        // re-enable the class; a valid sensor sample is still required to command.
        // This does not disable PWM or detect every possible disconnected sensor.
        stop();
        hasSample = false;
        state = State.SENSOR_FAULT;
    }
    /** Normalize a DIRECTION into [-pi, pi), not a physical movement error. */
    private static double wrap(double angle) {
        double result = angle % TAU;
        if (result >= Math.PI) {
            result -= TAU;
        }
        if (result < -Math.PI) {
            result += TAU;
        }
        return result;
    }
    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
