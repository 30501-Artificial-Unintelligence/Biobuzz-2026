import org.firstinspires.ftc.teamcode.utils.SOTMMath;

/** Standalone Java test; synthetic calibration is NOT robot tuning data. */
public final class SOTMMathTest {
    private static int count;
    private static final SOTMMath.ShotTable TABLE = new SOTMMath.ShotTable(
            new double[]{10, 200}, new double[]{1000, 4800}, new double[]{0.5, 0.5});
    private static void check(boolean value) {
        count++;
        if (!value) throw new AssertionError("Check " + count);
    }
    private static void near(double actual, double expected, double tolerance) {
        check(Double.isFinite(actual) && Math.abs(actual - expected) <= tolerance);
    }
    private static SOTMMath.Solution shot(double vx, double vy, double ax, double ay, double delay) {
        return SOTMMath.solve(0, 0, 0, vx, vy, ax, ay, 100, 0, delay, TABLE, 6000);
    }
    public static void main(String[] args) {
        SOTMMath.Solution still = shot(0, 0, 0, 0, 0);
        check(still.valid); near(still.targetRpm, 2800, 1e-9);
        near(still.turretAngleRadians, 0, 1e-9);
        SOTMMath.Solution toward = shot(20, 0, 0, 0, 0.1);
        check(toward.valid); near(toward.virtualGoalX, 88, 1e-9);
        check(toward.targetRpm < still.targetRpm);
        SOTMMath.Solution away = shot(-20, 0, 0, 0, 0.1);
        check(away.valid); check(away.targetRpm > still.targetRpm);
        SOTMMath.Solution side = shot(0, 20, 0, 0, 0.1);
        check(side.valid); near(side.virtualGoalY, -12, 1e-9);
        check(side.turretAngleRadians < 0);
        // Accelerating chassis shifts release position by .5*a*d^2 and adds
        // a*d*T inherited drift, but does not accelerate the airborne ball.
        SOTMMath.Solution accelerating = shot(0, 0, 10, 0, 0.2);
        check(accelerating.valid); near(accelerating.virtualGoalX, 98.8, 1e-9);
        near(shot(0, 0, 100, 0, 0).virtualGoalX, 100, 1e-9);
        SOTMMath.Solution rotated = SOTMMath.solve(0, 0, Math.PI/2,
                0, 0, 0, 0, 100, 0, 0, TABLE, 6000);
        near(rotated.turretAngleRadians, -Math.PI/2, 1e-9);
        check(!shot(Double.NaN, 0, 0, 0, 0).valid);
        check(!shot(0, 0, 0, 0, -1).valid);
        check(!SOTMMath.solve(0,0,0,0,0,0,0,100,0,0,TABLE,2000).valid);
        check(!SOTMMath.solve(0,0,0,0,0,0,0,300,0,0,TABLE,6000).valid);
        check(!SOTMMath.solve(0,0,0,0,0,0,0,100,0,0,null,6000).valid);
        check(!SOTMMath.solve(0,0,0,0,0,0,0,0,0,0,TABLE,6000).valid);
        // Analytic fixed point for T = .2 + .003*distance and vx=20:
        // distance = 100 - 20*(.1 + .2 + .003*distance) = 94/1.06.
        SOTMMath.ShotTable variable = new SOTMMath.ShotTable(
                new double[]{10,200}, new double[]{1000,4800}, new double[]{.23,.8});
        SOTMMath.Solution iterated = SOTMMath.solve(0,0,0,20,0,0,0,100,0,.1,variable,6000);
        check(iterated.valid); near(iterated.effectiveDistanceInches,94/1.06,.01);
        // Sweep both directions and check reconstructed horizontal ball landing.
        for (int vx = -40; vx <= 40; vx += 10) {
            for (int vy = -40; vy <= 40; vy += 10) {
                SOTMMath.Solution s = shot(vx,vy,0,0,.1);
                check(s.valid);
                near(vx*.1 + s.effectiveDistanceInches*Math.cos(s.turretAngleRadians)
                        + vx*s.flightSeconds,100,1e-8);
                near(vy*.1 + s.effectiveDistanceInches*Math.sin(s.turretAngleRadians)
                        + vy*s.flightSeconds,0,1e-8);
            }
        }
        boolean rejected=false;
        try { new SOTMMath.ShotTable(new double[]{20,10},new double[]{1,2},new double[]{1,2}); }
        catch (IllegalArgumentException e) { rejected=true; }
        check(rejected);
        System.out.println("Passed " + count + " assertions");
    }
}
