package org.firstinspires.ftc.teamcode.utils;

/** Settled samples in both directions characterize switch width and backlash. */
public final class TurretHomeSweep {
    public enum State { IDLE, INCREASING, DECREASING, COMPLETE, FAILED, CANCELLED }
    private State state = State.IDLE;
    private double command;
    private double commandTime;
    private double waitSeconds;
    private double step;
    private double settle;
    private int index, steps, phase;
    private boolean sampled, previousActive;
    private double previousPosition, entry;
    private double upLow, upHigh, downLow, downHigh;
    private String message = "A starts a full sweep.";

    public void start(double now, double requestedStep, double settleSeconds) {
        if (!Double.isFinite(requestedStep) || requestedStep < 0.0005 || requestedStep > 0.02
                || !Double.isFinite(settleSeconds) || settleSeconds < 0.05 || settleSeconds > 1.0) {
            fail("Set STEP to 0.0005..0.02 and SETTLE_SECONDS to 0.05..1.");
            return;
        }
        steps = (int) Math.ceil(1.0 / requestedStep);
        step = 1.0 / steps;
        settle = settleSeconds;
        index = 0;
        resetPass();
        state = State.INCREASING;
        message = "Sweeping 0 to 1.";
        move(0, now, 1.5); // Allow the initial move to finish before sampling.
    }

    /** active must be stable for the caller's debounce interval. */
    public void update(double now, boolean active, boolean stable) {
        if (!running()) return;
        double elapsed = now - commandTime;
        if (elapsed > waitSeconds + 1.0 && !stable) {
            fail("Switch is unstable. Check reed switch wiring.");
            return;
        }
        if (elapsed < waitSeconds || !stable) return;
        if (!sampled) {
            if (active) {
                fail("Switch active at sweep endpoint. Check polarity or home location.");
                return;
            }
            sampled = true;
        } else if (active && !previousActive) {
            if (phase != 0) {
                fail("Multiple active ranges. Check the magnet and sensor.");
                return;
            }
            entry = (previousPosition + command) / 2.0;
            phase = 1;
        } else if (!active && previousActive) {
            double exit = (previousPosition + command) / 2.0;
            double low = Math.min(entry, exit);
            double high = Math.max(entry, exit);
            if (state == State.INCREASING) { upLow = low; upHigh = high; }
            else { downLow = low; downHigh = high; }
            phase = 2;
        }
        previousActive = active;
        previousPosition = command;
        boolean end = state == State.INCREASING ? index == steps : index == 0;
        if (end) {
            if (phase != 2) {
                fail("No complete active range. Check sensor or use a smaller STEP.");
                return;
            }
            if (state == State.INCREASING) {
                state = State.DECREASING;
                resetPass();
                message = "Sweeping 1 to 0.";
                move(1, now, settle);
            } else {
                state = State.COMPLETE;
                message = "Sweep complete. X recalls forward or home. Adjust forward, then Y saves.";
            }
            return;
        }
        index += state == State.INCREASING ? 1 : -1;
        move(index * step, now, settle);
    }

    private void move(double position, double now, double delay) {
        command = position;
        commandTime = now;
        waitSeconds = delay;
    }
    private void resetPass() { sampled = false; previousActive = false; phase = 0; }
    private void fail(String reason) { state = State.FAILED; message = reason; }
    public void cancel() { state = State.CANCELLED; message = "Cancelled. Saved calibration unchanged."; }
    public boolean running() { return state == State.INCREASING || state == State.DECREASING; }
    public boolean complete() { return state == State.COMPLETE; }
    public State state() { return state; }
    public String message() { return message; }
    public double command() { return command; }
    public double step() { return step; }
    public double upLow() { return upLow; }
    public double upHigh() { return upHigh; }
    public double downLow() { return downLow; }
    public double downHigh() { return downHigh; }
    public double midpoint() { return (upLow + upHigh + downLow + downHigh) / 4.0; }
}
