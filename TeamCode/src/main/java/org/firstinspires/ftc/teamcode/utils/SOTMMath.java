package org.firstinspires.ftc.teamcode.utils;

/**
 * Virtual-goal solver for a FIXED hood. No hardware, Pedro or command dependency.
 * All XY quantities are field-relative: inches, inches/second, inches/second^2.
 * Angles are radians, times seconds, RPM uses ShooterSubsystemFF's encoder units.
 * Ignoring the turret's 2 mm offset means no rotational tangential velocity term.
 */
public final class SOTMMath {
    private SOTMMath() { }

    /** Measured stationary shots at ONE hood position and ONE ball type. */
    public static final class ShotTable {
        private final double[] distances, rpms, times;

        public ShotTable(double[] distancesInches, double[] motorRpms, double[] flightSeconds) {
            if (distancesInches == null || motorRpms == null || flightSeconds == null
                    || distancesInches.length < 2 || distancesInches.length != motorRpms.length
                    || distancesInches.length != flightSeconds.length) {
                throw new IllegalArgumentException("Supply at least two distance/RPM/flight-time rows");
            }
            distances = distancesInches.clone();
            rpms = motorRpms.clone();
            times = flightSeconds.clone();
            for (int i = 0; i < distances.length; i++) {
                if (!positive(distances[i]) || !positive(rpms[i]) || !positive(times[i])) {
                    throw new IllegalArgumentException("Shot-table values must be finite and positive");
                }
                if (i > 0 && distances[i] <= distances[i - 1]) {
                    throw new IllegalArgumentException("Shot distances must increase strictly");
                }
            }
        }

        private boolean contains(double distance) {
            return Double.isFinite(distance) && distance >= distances[0]
                    && distance <= distances[distances.length - 1];
        }

        private double interpolate(double distance, double[] values) {
            for (int i = 1; i < distances.length; i++) {
                if (distance <= distances[i]) {
                    double fraction = (distance - distances[i - 1]) / (distances[i] - distances[i - 1]);
                    return values[i - 1] + fraction * (values[i] - values[i - 1]);
                }
            }
            return values[values.length - 1];
        }
    }

    public static final class Solution {
        public final boolean valid;
        public final String status;
        public final double virtualGoalX, virtualGoalY;
        public final double turretAngleRadians, effectiveDistanceInches;
        public final double targetRpm, flightSeconds;

        private Solution(boolean valid, String status, double x, double y, double angle,
                         double distance, double rpm, double flight) {
            this.valid = valid;
            this.status = status;
            virtualGoalX = x;
            virtualGoalY = y;
            turretAngleRadians = angle;
            effectiveDistanceInches = distance;
            targetRpm = rpm;
            flightSeconds = flight;
        }

        private static Solution invalid(String reason) {
            return new Solution(false, reason, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN);
        }
    }

    /**
     * Call with the already-selected real goal. No target switching inside the
     * iteration. Pass zero acceleration initially; add filtered acceleration later.
     * releaseDelay is remaining time until ball exit, NOT necessarily the driver's
     * initial feed-button delay. Flight time excludes that mechanical delay.
     *
     * The returned virtual goal includes pre-release chassis displacement, so
     * atan2(virtualGoalY-robotY, virtualGoalX-robotX)-heading works unchanged.
     * The angle is relative to CURRENT heading; a future turret controller must
     * separately handle rotation/servo lag. A valid solution is not feed permission.
     */
    public static Solution solve(double robotX, double robotY, double heading,
                                 double vx, double vy, double ax, double ay,
                                 double goalX, double goalY, double releaseDelay,
                                 ShotTable table, double maxRpm) {
        if (table == null) return Solution.invalid("Shot table not configured");
        if (!Double.isFinite(robotX) || !Double.isFinite(robotY) || !Double.isFinite(heading)
                || !Double.isFinite(vx) || !Double.isFinite(vy)
                || !Double.isFinite(ax) || !Double.isFinite(ay)
                || !Double.isFinite(goalX) || !Double.isFinite(goalY)
                || !Double.isFinite(releaseDelay) || releaseDelay < 0 || !positive(maxRpm)) {
            return Solution.invalid("Invalid pose, motion or configuration");
        }

        // Acceleration affects launch position and inherited velocity ONLY before
        // release. Do not apply 0.5*a*(delay+flight)^2: that accelerates a free ball.
        double releaseShiftX = vx * releaseDelay + 0.5 * ax * releaseDelay * releaseDelay;
        double releaseShiftY = vy * releaseDelay + 0.5 * ay * releaseDelay * releaseDelay;
        double releaseVx = vx + ax * releaseDelay;
        double releaseVy = vy + ay * releaseDelay;
        double distance = Math.hypot(goalX - robotX, goalY - robotY);

        for (int iteration = 0; iteration < 30; iteration++) {
            // Never silently clamp/extrapolate an unmeasured shot.
            if (!table.contains(distance)) return Solution.invalid("Outside calibrated distance range");
            double flight = table.interpolate(distance, table.times);
            double virtualX = goalX - releaseShiftX - releaseVx * flight;
            double virtualY = goalY - releaseShiftY - releaseVy * flight;
            double dx = virtualX - robotX;
            double dy = virtualY - robotY;
            double nextDistance = Math.hypot(dx, dy);
            if (!table.contains(nextDistance)) return Solution.invalid("Outside calibrated distance range");

            if (Math.abs(nextDistance - distance) <= 0.01) {
                double rpm = table.interpolate(nextDistance, table.rpms);
                if (rpm > maxRpm) return Solution.invalid("Required RPM exceeds shooter limit");
                double angle = Math.atan2(dy, dx) - heading;
                angle = Math.atan2(Math.sin(angle), Math.cos(angle));
                return new Solution(true, "Valid", virtualX, virtualY, angle,
                        nextDistance, rpm, flight);
            }
            // Damping reduces oscillation when flight time varies with distance.
            distance = 0.5 * (distance + nextDistance);
        }
        return Solution.invalid("Flight-time iteration did not converge");
    }

    private static boolean positive(double value) {
        return Double.isFinite(value) && value > 0;
    }
}
