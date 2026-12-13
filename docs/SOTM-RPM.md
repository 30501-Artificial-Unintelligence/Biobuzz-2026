# Shooting on the move with a fixed hood

In **Teleop**, tap **gamepad 1 D-pad right** to toggle SOTM. It starts off.
Off uses normal Pedro turret tracking and manual shooter RPM. Up/down change
the setpoint by 250 RPM. On uses the virtual target for both turret direction
and flywheel RPM. X still toggles the shooter. Switching off restores the
manual setpoint from before activation. Release LB and B after switching
modes so a previous request cannot carry over.

Y retains chassis pose aim. RB retains vision aim, which can select a different
goal. While vision owns the chassis, SOTM suspends shooting. Stick motion
cancels chassis aim and restores the pose-based solution. Autonomous is unchanged.

## Collect the calibration

1. Leave SOTM off. Confirm that the saved turret forward position, the two
   servos' relative trim, robot starting pose and alliance are correct. Verify
   the turret points at the intended goal on both halves of the field.
2. Compare **Real goal distance (in)** with the horizontal distance from the
   robot pose origin to the goal center. The model treats the turret as centered.
   Correct pose or goal errors before recording shots.
3. Use one fixed hood setting and one ball type. At each distance, tune manual
   RPM until shots repeat. For finer adjustment, edit ShooterSubsystemFF.targetRpm
   in Panels. Verify actual RPM settles near the setpoint. The existing 3200 RPM
   setting is only a starting point.
4. Record slow-motion video. Count frames from the ball leaving the shooter to
   the ball reaching the goal plane. Divide by capture FPS for flight seconds.
   Repeat and use the median. Also measure the time from the transfer starting
   to push the ball to ball exit. This is the initial estimate for RELEASE_DELAY_S.
   The 0.300 s LB wait precedes transfer motion. The solver updates throughout
   that wait, so adding it to every solution would overpredict motion.
5. Enter 2–6 consecutive rows in **SOTMCalibration** in Panels. Use 4–6 if
   possible. Cover close to far shots with extra distance at both ends to
   accommodate motion. All three values in each used row must be positive.
   Distances must increase. Leave unused trailing rows at zero.

| Distance in inches | Commanded motor RPM | Flight time in seconds |
|---|---|---|
| D1_IN | RPM1 | FLIGHT1_S |
| D2_IN | RPM2 | FLIGHT2_S |
| D3_IN | RPM3 | FLIGHT3_S |
| D4_IN | RPM4 | FLIGHT4_S |
| D5_IN | RPM5 | FLIGHT5_S |
| D6_IN | RPM6 | FLIGHT6_S |

Set RELEASE_DELAY_S to a measured nonnegative value. The shipped -1 means
unmeasured. Each switch to ON snapshots the values. Toggle off and on after
editing. To keep a verified table across app restarts, put the results in
[the calibration defaults](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/utils/SOTMCalibration.java).

## Check the motion correction

- Start stationary. Verify the interpolated RPM at recorded distances and at
  intermediate points. The effective distance should equal the real distance.
- Check **Field vx / vy (in/s)** against a known straight drive and a strafe.
  Positive field X or Y motion should increase the matching pose coordinate.
  Repeat after turning the chassis 90 degrees. Velocity stays in field axes.
- Drive slowly toward and away from the goal at steady speed. Effective distance
  should decrease toward the goal and increase away from it. RPM follows the table.
- Strafe both ways at steady speed. The turret should aim opposite the drift.
  If shots drift with the robot, check for underestimated flight time or release
  delay. If they miss against travel, check for overestimates. Compare the first
  ball with subsequent balls before changing a single delay for all shots.

## Model and limits

TeleOp reads pose and velocity from the same Pedro update. Pinpoint is
configured in inches with X/Y pod offsets of -98.5 and -16 mm. Foresight's
85.97 in/s forward and 69.30 in/s strafe limits and deceleration parameters
are drivetrain settings. Shot prediction uses measured velocity directly.
Blue goals are (86,60) and (86,84), red goals (58,60) and (58,84). At Y = 72
inches or above, the upper goal is selected.

The solver from codex/sotm-rpm iterates flight time at the effective range.
With constant velocity, virtual goal = real goal minus field velocity times
(release delay + flight time). Acceleration inputs are zero. Fast turns,
acceleration, servo lag, backlash and changing ball compression can increase
error. The turret uses open-loop position commands. Reachability does not
confirm that it has finished moving.

Without a valid calibration or solution, the automatic RPM setpoint is zero,
the stopper stays closed, and the turret follows the real goal. Check the
SOTM status for missing data, vision aim, invalid motion, an out-of-range
iteration, convergence failure or excessive RPM. A valid shot still requires
a reachable angle and the existing shooter readiness check. Toggle off for
manual RPM control.

Run `bash tests/run-sotm-tests.sh` with a JDK to check the solver against
synthetic data. The test values are unrelated to robot calibration.
