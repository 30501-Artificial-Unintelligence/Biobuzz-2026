# Preliminary SOTM: fixed hood, RPM only

Based on `fix-auto-aim`. `SOTMMath` is a hardware-independent virtual-goal
solver. TeleOp can apply its RPM output. It does **not** enable the turret or
change the existing stationary pose/vision aiming controllers. The compensated
relative angle is telemetry only. This is not complete moving-shot control:
sideways motion needs that angle applied by a turret or moving chassis controller.
No hood command or new ballistics constants are introduced.

## Calibration and enablement

In `blueTeleop.java`, leave `SOTM_RPM_ENABLED = false` until calibration is ready.
Disabled mode retains manual D-pad RPM selection and existing feeding behavior.

1. Keep the hood at one fixed position. Use one ball type throughout calibration.
2. Record at least two successful stationary shots, spanning your useful range:
   distance from shooter exit to target (inches), commanded motor RPM in the
   existing shooter subsystem's units, and time from ball exit to target (seconds).
3. Put those rows into `SHOT_DISTANCE_IN`, `SHOT_RPM`, and `SHOT_FLIGHT_SECONDS`.
   Distances must be strictly increasing. Arrays have equal lengths. Values are
   finite and positive. Add rows where the response is nonlinear.
4. Set `SHOT_RELEASE_DELAY_SECONDS` from measured remaining time until ball exit.
   It is NOT automatically the existing 0.3-second pre-feed button timer. This
   first version uses a constant estimate; startup delay and subsequent balls can
   differ, so verify both. Timing must agree with when the computed setpoint is used.
5. Set `SOTM_RPM_ENABLED = true`, rebuild, and test stationary shots first.
   D-pad RPM changes are ignored in this mode. X still enables/disables the shooter.
6. Verify the field pose and field velocity signs. Compare stationary, toward-goal,
   and away-from-goal RPM; observe the required sideways lead in telemetry.

No real calibration values were supplied, so the arrays are intentionally empty.
Enabling without calibration reports a status and disables automatic RPM/feed.
No extrapolation, silent RPM saturation, or stale-solution reuse is allowed.
An invalid solution closes the stopper and inhibits requested feed. The existing
manual feed behavior for valid solutions is retained; validity is NOT an alignment
or flywheel-speed readiness check. Vision aiming blocks this RPM mode because its
selected goal is not necessarily the pose-selected goal.

## Flow and units

After the single `follower.update()`, TeleOp reads cached `pose()` and `velocity()`.
Blue/red coordinates already in the branch are selected by alliance and Y=72.
Exactly Y=72 uses the upper target. The utility receives that one selected target.
There is no extra Pinpoint update. No turret hardware is instantiated.

`SOTMMath.solve` accepts current XY/heading, field velocity and acceleration,
real goal XY, release delay, the measured table, and maximum allowed RPM.
XY is inches; velocity inches/s; acceleration inches/s²; heading radians.
TeleOp passes zero acceleration for now. Future acceleration input must be filtered
and reset after localization resets or long loop gaps.

For release delay d and flight time T, offset the target by:

    velocity*(d + T) + acceleration*(0.5*d*d + d*T)

Acceleration is assumed constant only before release. Recompute effective distance
and interpolate flight time until distance converges within 0.01 inch (30 damped
iterations maximum). Then interpolate RPM at the effective distance. Reject
unmeasured range, invalid inputs, excessive RPM, and nonconvergence. Near table
boundaries an intermediate iterate can also reject a shot conservatively.

The result includes validity/status, virtual XY, robot-relative turret angle,
effective distance, RPM, and flight time. The virtual XY incorporates predicted
release displacement so existing current-pose atan2 geometry can consume it later.
The angle is relative to current heading; turret lag/rotation prediction is separate.
For fixed-hood shots, the measured RPM/time table encodes the stationary trajectory.
Slippage, drag and changing ball compression still require empirical tuning.

## Verification

Run `bash tests/run-sotm-tests.sh` with JDK 9+ (compiles Java 8-compatible code).
Tests use synthetic data, never suggested robot calibration. They cover stationary
RPM, approach/recede, sideways lead, heading conversion, pre-release acceleration,
variable-flight-time convergence, reconstructed horizontal landing, and rejections.
Full Android compilation must also run in Android Studio / an Android SDK build
machine. This development environment could not download Gradle 9.1.0.
