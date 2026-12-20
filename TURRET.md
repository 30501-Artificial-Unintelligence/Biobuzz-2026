# Incremental turret commissioning

Use **Turret Characterization Test** before running an Auto. Auto will seek the reed and hold forward. TeleOp enables the turret by default. Set DISABLE_TURRET true for manual aiming with PWM off. When enabled it homes unless a recent, settled Auto or pre-match reference still agrees with the count. D-pad left rehomes and retains active aim. D-pad right toggles stationary aim, including during search. Aim starts off and SOTM is off.

## Hardware

- Two goBILDA Torque servos programmed and configured as continuous rotation, turretServo and turretServo2. Both receive the same command. Verify they cooperate before loading them.
- Connect the [ELC V2](https://eastloopcomponents.com/products/elc-encoder-v2) quadrature output to Control Hub motor encoder 0. Confirm motor_one is the motor on that hub and port. Edit ENCODER_MOTOR in TurretCalibration.java if necessary. The port number check cannot distinguish two hubs. ShooterSubsystemFF reads motor_two. The turret only reads the raw controller count, and A sets a software offset.
- With 48T driving 24T, one servo revolution produces two intermediate turns. The ELC measures intermediate turns directly. Turret degrees per count = ENCODER_SIGN × 360 × PINION_TEETH / (4000 × 57). This cannot measure play after the intermediate shaft.
- turretHome is a digital reed switch (active low digital channel or touch sensor). TeleOp, Red Lower and Turret Home Test use HOME_CW_ENTRY_DEG = −78.95° with 300 ms for reversal and a 30° coast limit. Other autos retain LEGACY_HOME_CW_ENTRY_DEG = −70.31° and 150 ms. A different entry angle invalidates the Auto handoff and TeleOp homes again.

## Check the intermediate pinion before powered tests

In **Turret Home Test** leave X released so PWM stays off. The test waits for A. Face forward outside the reed window and tap A. Each new A press clears both reed windows and the gear estimate, and sets the current position to zero for this run. Ticks from A shows displacement even if the switch triggers twice. Extra nearby passes are ignored. After powered homing with X, set forward again with A before starting another test. Turn slowly by hand all the way through the reed until inactive. Continue in the same direction through the next complete pass. The test measures raw ticks between the two entries, independent of PINION_TEETH. Keep going for another pass to repeat. Reversing starts a new pair and still measures the other reed direction.

With 4000 counts per encoder turn, a 57T ring and one reed window per turret turn, expect 6514 ticks for 35T or 6333 for 36T. The test labels estimates within 0.25 tooth. If inconclusive, check for missed passes, extra magnets or an incorrect encoder CPR. The test never writes calibration. Set TurretCalibration.PINION_TEETH in Panels to the repeatable result, face forward, tap A and remeasure the reed window. Update the Java default for future restarts.

## Bench sequence

Clear the full rotation path. D-pad left/right changes modes while X is released. Hold X to run one sequence. Release X or press B to stop. Release X before retrying. A resets the origin and faults while stopped. Re-zero after changing calibration or signs in Panels. Stop if the servos fight, the encoder stays flat or the mechanism binds.

1. PASSIVE leaves PWM off. Face forward, tap A and turn the turret 90 degrees left by hand. Expect +90 degrees and about 1583 counts in magnitude for 36T or 1629 for 35T. Check COUNTS_PER_REV if the scale differs. Flip ENCODER_SIGN if left is negative.
2. JOG uses JOG_POWER for up to 0.5 s. Start at +0.04. Positive must turn left. Adjust SERVO_SIGN if needed, then check negative. Test both directions before continuing.
   If 0.15 barely moves, check for binding or opposed servos before trying single ±0.16, ±0.18 and at most ±0.20 jogs. Stop on buzzing or binding. Check Last jog for signed travel in both directions. If motion remains weak at 0.20, inspect power, servo programming and the gear train before continuing.
3. Set SWEEP_MAX to a power that reliably moves both ways (default 0.15, maximum 0.20). FRICTION ramps in steps of SWEEP_MAX/30 every 250 ms with a 1 s peak in each direction (32.5 s total). At peak the turret must move at least 0.5 degrees in 750 ms or the test stops. VELOCITY alternates directions at seven levels (28 s), adding two levels above 0.15 when enabled (36 s). Both run independently of MAX_POWER. Repeat three times. Compare rising and falling thresholds and check variation with position. Start kS_LEFT and kS_RIGHT conservatively below repeatable breakaway and tune separately. The summary uses 0.5 degrees per plateau as a movement heuristic.
4. Face forward and tap A again. PID runs TARGET_DEG for 4 s. Try +10 and -10. Tune kP, then kD, with kI initially zero. STEPS commands +10, 0, -10, 0 and repeats for 30, 50, 60, 90 and 180 degrees, 3 s per leg. Targets are relative to A. No trim pulses. Compare final errors against a 3 degree median and 4 degree worst case. Validate with a physical pointer too.
5. Verify clockwise homing as described below before match use.

## Clockwise homing

For optional pre-match homing, set HOME_TEST_TARGET_DEG to 0 in Turret Home Test. Face forward, tap A and hold X until settled. While still holding X, tap Y when prompted. This stops the servos and saves a one-use reference if within 3° of forward and the reed is clear. Release X and stop the test. A or B before stopping discards the save. Start Red Lower or TeleOp within two minutes of pressing Y, without restarting the app or initializing another turret mode. A changed calibration, active switch or encoder movement over 3° causes a fresh search. Keep the turret clear at Start.

With PWM off, face forward and tap A in Turret Home Test. Turn clockwise by hand through the reed. Set HOME_CW_ENTRY_DEG to the first Right CW entry angle and repeat to confirm. Re-zero after edits. Check for multiple windows. Leave the switch inactive before starting if possible. Starting inside a window uses the entry angle immediately and can bias the reference by the window width.

Clear the entire rotation path. Hold X to test, release X or press B to stop. HOME_POWER defaults to 1.0 clockwise. For commissioning, use 0.20 first and compare Reference error vs A at low and full speed. The first active sample sets the reference and starts shortest-path PID immediately. The target defaults to forward. Set HOME_TEST_TARGET_DEG to try a different bearing. Confirm physical alignment before Auto. At high speed a short contact may fall between loop samples.

After 270° of clockwise travel without a reed sample, search continues at HOME_SLOW_POWER (0.20). The incremental count alone cannot establish forward. No contact by 380° or 10 seconds triggers a fault. A contact that remains active more than 20° from the captured edge also stops the turret. In match use, enabled tracking goes directly to the latest target on acquisition. Feed requires alignment while aiming.

## Logs

Stop the OpMode before copying. From the repo root with ADB connected, run

```
adb pull /sdcard/FIRST/turret-logs .
py tools/turret_summary.py turret-logs
```

The summary processes completed incremental CSVs. Power is the signed servo command after SERVO_SIGN. Open-loop request is before SERVO_SIGN. The voltage column reads the Hub battery sensor. Repeat characterization after changing servos, servo count or gearing.

## Turret Tracking Test

Park the chassis. The OpMode simulates target bearings and moves the real turret. It does not use vision, odometry or the shooter. Verify clearance for continuous turns, including wiring. Use the same TurretCalibration values as your step run. Confirm the pinion is set to 35 and tolerance to 2 degrees. PID is capped at 0.50. Only clockwise fast homing can use 1.0.

1. Choose a path with D-pad left/right. Set TurretTrackingTest.SPEED_DPS in Panels before starting (15–120, default 30).
2. Face forward and tap A with X released before each run. Hold X until Done. Release X or press B to abort. The controller stops if tracking falls over 90 degrees behind.
3. Start with FRONT (0 to +60 to −60 to 0), then REAR (0 to +210 to +150 to +210 to 0, crossing ±180 four times). ORBIT_CCW and ORBIT_CW each circle once. DOUBLE_CCW and DOUBLE_CW each circle twice. Each path ends with one second at forward.
4. Compare moving time within ±3 degrees, RMS error and worst error at 30, 60 and 90 degrees/s. The last stationary second is excluded. Check the CSV for any reversal during a constant direction orbit. The wraps counter counts target crossings.
5. Copy /sdcard/FIRST/turret-logs/orbit-*.csv with the same directory pull as above. Plot target_cont_deg against angle_deg for continuous turns. bearing_deg wraps at ±180. error_deg is the shortest signed difference.

## Match recovery

TeleOp, Auto and Turret Home Test pause only turret output on transient stalls, timing gaps, a single implausible count or delayed reversal. After 200 ms of monitoring, the controller resumes the latest target or continues the unfinished search at slow speed. Home travel and time limits still apply. The retry budget resets after three seconds without a new fault. A repeated wrong direction, persistent bad feedback, exhausted retries, invalid settings or a missing or stuck switch lock out turret motion. Check the mechanism and press D-pad left to rehome in TeleOp. Aim selection persists. Release and press the feed control again after recovery.

In normal enabled operation, feed stays gated during recovery. A permanent turret fault skips the autonomous shot with the gate closed and preserves the path sequence. DISABLE_TURRET remains the explicit manual aiming override. Characterization and orbit logs still end on faults.
