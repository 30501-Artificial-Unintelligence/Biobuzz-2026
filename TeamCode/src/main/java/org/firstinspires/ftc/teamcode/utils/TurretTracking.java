package org.firstinspires.ftc.teamcode.utils;

import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/**
 * Points the turret at one of two fixed field targets using the CURRENT pose.
 * An optional SOTM solution supplies the compensated angle for the same field goal.
 * Stationary aim and range use the turret pivot on the chassis centerline.
 *
 * Coordinates: x/y in inches, heading in radians; heading zero faces field +X
 * and positive rotation is counterclockwise. All targets and the starting pose
 * must use the same field coordinate system.
 *
 * Construct once after constructing/calibrating Turret:
 *
 *   tracking = new TurretTracking(turret,
 *           new TurretTracking.Target(LOWER_TARGET_X, LOWER_TARGET_Y),
 *           new TurretTracking.Target(UPPER_TARGET_X, UPPER_TARGET_Y),
 *           FIELD_MIDPOINT_Y);
 *
 * LOWER_TARGET means the target to use while the ROBOT is in the lower half.
 * It does not require that target itself to be located in the lower half.
 * A midpoint of 72 inches assumes a field Y range of 0..144 inches.
 * Supply your actual goal coordinates; no guessed goal locations are included.
 *
 * Pedro 3 active TeleOp loop, AFTER setting manual drive inputs:
 *
 *   follower.update();
 *   Pose pose = follower.pose();  // com.pedropathing.math.Pose
 *   tracking.update(pose.x(), pose.y(), pose.heading());
 *
 * tracking.update() sends the servo command directly.
 * It never updates Pedro or Pinpoint. TeleOp owns the single follower update.
 * Call tracking.stop() from TeleOp stop(). Do not call tracking.update() during
 * init unless you intentionally want the turret to move before Start.
 */
public final class TurretTracking {
    private static final double PIVOT_REARWARD_INCHES = 28.395 / 25.4;

    public enum FieldHalf { LOWER, UPPER }

    /** Immutable target coordinates in the same field frame as the robot pose. */
    public static final class Target {
        public final double xInches;
        public final double yInches;

        public Target(double xInches, double yInches) {
            requireFinite("Target X", xInches);
            requireFinite("Target Y", yInches);
            this.xInches = xInches;
            this.yInches = yInches;
        }
    }

    private final TurretSubsystem turret;
    private final Target lowerHalfTarget;
    private final Target upperHalfTarget;
    private final double midpointYInches;

    // These describe the most recent update and are useful for telemetry.
    private FieldHalf selectedHalf;
    private boolean hasValidAim;
    private double requestedAngleRadians = Double.NaN;
    private double distanceInches = Double.NaN;

    public TurretTracking(TurretSubsystem turret, Target lowerHalfTarget,
                          Target upperHalfTarget, double midpointYInches) {
        if (turret == null) {
            throw new IllegalArgumentException("Turret must be supplied");
        }
        if (lowerHalfTarget == null || upperHalfTarget == null) {
            throw new IllegalArgumentException("Both field targets must be supplied");
        }
        requireFinite("Field midpoint Y", midpointYInches);
        this.turret = turret;
        this.lowerHalfTarget = lowerHalfTarget;
        this.upperHalfTarget = upperHalfTarget;
        this.midpointYInches = midpointYInches;
    }

    public Target targetForY(double y) {
        return y < midpointYInches ? lowerHalfTarget : upperHalfTarget;
    }

    /** Call once per active loop with Pedro's freshly updated, cached pose. */
    public void update(double robotXInches, double robotYInches,
                       double robotHeadingRadians) {
        update(robotXInches, robotYInches, robotHeadingRadians, null);
    }

    public void update(double robotXInches, double robotYInches,
                       double robotHeadingRadians, SOTMMath.Solution shot) {
        if (!finite(robotXInches) || !finite(robotYInches)
                || !finite(robotHeadingRadians)) {
            // Do not keep reporting readiness for an old aim after invalid input.
            stop();
            return;
        }

        Target target = targetForY(robotYInches);
        selectedHalf = robotYInches < midpointYInches ? FieldHalf.LOWER : FieldHalf.UPPER;

        // Rotate the rearward offset into the field frame. Goal selection still uses robot Y.
        double pivotX = robotXInches - PIVOT_REARWARD_INCHES * Math.cos(robotHeadingRadians);
        double pivotY = robotYInches - PIVOT_REARWARD_INCHES * Math.sin(robotHeadingRadians);
        double deltaX = target.xInches - pivotX;
        double deltaY = target.yInches - pivotY;
        distanceInches = Math.hypot(deltaX, deltaY);

        // At the target's exact XY location there is no meaningful aim direction.
        // The tiny epsilon handles numerical coincidence; it is not a shot range.
        if (!finite(distanceInches) || distanceInches < 1e-6) {
            hasValidAim = false;
            requestedAngleRadians = Double.NaN;
            turret.stop();
            return;
        }

        // Keep tracking the real goal when no valid moving shot exists.
        requestedAngleRadians = shot != null && shot.valid
                ? shot.turretAngleRadians
                : wrapRadians(Math.atan2(deltaY, deltaX) - wrapRadians(robotHeadingRadians));
        hasValidAim = true;

        turret.trackHomed(requestedAngleRadians);
    }

    /** True only after the measured turret has settled on the requested aim. */
    public boolean isAligned() {
        return hasValidAim && turret.isAligned();
    }

    public boolean hasValidAim() { return hasValidAim; }
    public FieldHalf getSelectedHalf() { return selectedHalf; }

    /** Null before the first valid pose or after stop(). */
    public Target getSelectedTarget() {
        if (selectedHalf == null) return null;
        return selectedHalf == FieldHalf.LOWER ? lowerHalfTarget : upperHalfTarget;
    }

    /** Robot-relative direction; Turret may choose its equivalent at the wrap seam. */
    public double getRequestedAngleRadians() { return requestedAngleRadians; }
    public double getDistanceInches() { return distanceInches; }

    /** Stop both CR servos and clear aim readiness. */
    public void stop() {
        hasValidAim = false;
        selectedHalf = null;
        requestedAngleRadians = Double.NaN;
        distanceInches = Double.NaN;
        turret.stop();
    }

    /** Normalize a direction into [-pi, pi). Mechanical wrapping stays in Turret. */
    private static double wrapRadians(double angle) {
        double result = angle % (2.0 * Math.PI);
        if (result >= Math.PI) result -= 2.0 * Math.PI;
        if (result < -Math.PI) result += 2.0 * Math.PI;
        return result;
    }

    private static void requireFinite(String name, double value) {
        if (!finite(value)) {
            throw new IllegalArgumentException(name + " must be a finite number");
        }
    }

    private static boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
