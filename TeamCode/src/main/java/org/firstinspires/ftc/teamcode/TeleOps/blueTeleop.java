package org.firstinspires.ftc.teamcode.TeleOps;


import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Vector;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem_Motor;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystemFF;
import org.firstinspires.ftc.teamcode.subsystems.StopperSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LightSubsystem;
import org.firstinspires.ftc.teamcode.utils.OpModeStorage;
import org.firstinspires.ftc.teamcode.utils.TurretTracking;
import org.firstinspires.ftc.teamcode.utils.AutoAim;
import org.firstinspires.ftc.teamcode.utils.SOTMMath;
import org.firstinspires.ftc.teamcode.utils.AutoAimVision;
import org.firstinspires.ftc.teamcode.utils.PowerMonitor;


@TeleOp(name = "Teleop")
public class blueTeleop extends OpMode {
    private Follower follower;
    private TurretTracking tracking;
    private AutoAim autoAim;
    private AutoAimVision visionAim;
    private PowerMonitor powerMonitor;


    /**subsystems declaration
     *
     */

    private IntakeSubsystem_Motor intake;
    private ShooterSubsystemFF shooter;
    private TurretSubsystem turret;
    private StopperSubsystem stopper;
    private VisionSubsystem vision;
    private LightSubsystem light;

    /**button edges
     *
     */
    private boolean prevA = false;
    private boolean prevX = false;
    private boolean prevUp = false;
    private boolean prevDown = false;
    private boolean prevPoseButton, prevVisionButton;

    /**Subsystem states
     *
     */
    public boolean intakeOn = true;
    private boolean shooterEnabled = false;
    private static final double DEFAULT_RPM = 3200;
    private static final double RPM_STEP = 250;
    private static final double MAX_RPM = 6000;
    private static final double MIN_RPM = 0;

    // RPM-only development mode: turret/heading compensation is telemetry only.
    // Enable only after entering measured stationary shots for the fixed hood.
    private static final boolean SOTM_RPM_ENABLED = false;
    private static final double[] SHOT_DISTANCE_IN = {};
    private static final double[] SHOT_RPM = {};
    private static final double[] SHOT_FLIGHT_SECONDS = {};
    // Measure the remaining feed-to-ball-exit delay; NaN marks unset calibration.
    private static final double SHOT_RELEASE_DELAY_SECONDS = Double.NaN;
    private SOTMMath.ShotTable shotTable;
    private SOTMMath.Solution shotSolution;
    private String sotmStatus = "Disabled";
    private double manualRpm = DEFAULT_RPM;

    private boolean shooting = false;
    //Shooting Boost
    private boolean SHOOT_BOOST_ENABLED = false;
    private long shootBoostStartNs = 0;

    private static final double BOOST_PER_SECOND = 0.5;
    private static final double MAX_SHOOT_BOOST = 0.15;
    private boolean prevShootBumper = false;
    private long feedStartNs = 0;
    private long transferResumeNs = 0;
    private long bumperActiveUntilNs = 0;
    private static final long MIN_BUMPER_NS = 1_000_000_000L;
    private boolean prevEffectiveBumper = false;


    /**configs
     *
     */
    TurretSubsystem.Config turretConfig = new TurretSubsystem.Config();

    /**
     * Aiming
     */
    // Fill these with the two target positions in your Pedro field coordinates.
    // Goal coordinates in Pedro field coordinates (inches)
    private static final double BLUE_LOWER_GOAL_X = 86.0;
    private static final double BLUE_LOWER_GOAL_Y = 60.0;
    private static final double BLUE_UPPER_GOAL_X = 86.0;
    private static final double BLUE_UPPER_GOAL_Y = 84.0;

    private static final double RED_LOWER_GOAL_X = 58.0;
    private static final double RED_LOWER_GOAL_Y = 60.0;
    private static final double RED_UPPER_GOAL_X = 58.0;
    private static final double RED_UPPER_GOAL_Y = 84.0;

    private double lowerGoalX, lowerGoalY;
    private double upperGoalX, upperGoalY;

    // 0 = shooter points forward along robot +X
    private static final double SHOOTER_OFFSET = 0.0;

    // Assumes the field runs from Y = 0 to Y = 144 inches.
    private static final double FIELD_MIDPOINT_Y = 72.0;

    private static final double DRIVE_DEADBAND = 0.08;

    private enum AimMode {
        NONE,
        POSE,
        VISION
    }

    private AimMode aimMode = AimMode.NONE;

    /**
     * Alliance selection
     */

    private int allianceChoice = 0; // 0 = Auto, 1 = Blue, 2 = Red
    private boolean isBlue = true;

    /**
     * Power Limiter
     */
    // Drive power reduction
    private boolean driveLimited = false;
    private static final double POWER_LIMIT_W = 160.0;
    private static final double POWER_RELEASE_W = 140.0;
    private static final double REDUCED_DRIVE_SCALE = 0.6;

    // Joystick slew limiter: command change per second
    private static final double DRIVE_SLEW_RATE = 2.5;
    private static final double TURN_SLEW_RATE = 3.0;

    private double limitedForward = 0;
    private double limitedStrafe = 0;
    private double limitedTurn = 0;

    // Loop-time monitor
    private long previousLoopNs = 0;
    private long loopCount = 0;
    private double loopMs = 0;
    private double averageLoopMs = 0;
    private double maxLoopMs = 0;

    @Override
    public void init() {
        // Replace with the measured voltage when the turret points forward.
        turretConfig.encoderCenterVolts = 1.5;

        follower = Constants.create(hardwareMap);

        intake = new IntakeSubsystem_Motor(hardwareMap);
        shooter = new ShooterSubsystemFF(hardwareMap);
        stopper = new StopperSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        light = new LightSubsystem(hardwareMap);

        visionAim = new AutoAimVision(follower, vision);
        visionAim.setSelectionMode(
                VisionSubsystem.SelectionMode.MOST_TAGS
        );
        //turret = new TurretSubsystem(hardwareMap, turretConfig);

        shooter.setTargetRpm(DEFAULT_RPM);
        if (SOTM_RPM_ENABLED) {
            try {
                shotTable = new SOTMMath.ShotTable(
                        SHOT_DISTANCE_IN, SHOT_RPM, SHOT_FLIGHT_SECONDS);
                sotmStatus = "Waiting for pose";
            } catch (IllegalArgumentException error) {
                sotmStatus = error.getMessage();
            }
        }
        stopper.off();

        powerMonitor = new PowerMonitor(hardwareMap);

        /*
        tracking = new TurretTracking(
                turret,
                new TurretTracking.Target(LOWER_TARGET_X, LOWER_TARGET_Y),
                new TurretTracking.Target(UPPER_TARGET_X, UPPER_TARGET_Y),
                FIELD_MIDPOINT_Y
        );

         */
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_down && !prevDown) {
            allianceChoice++;
            if (allianceChoice > 2) allianceChoice = 0;
        }

        if (gamepad1.dpad_up && !prevUp) {
            allianceChoice--;
            if (allianceChoice < 0) allianceChoice = 2;
        }

        prevDown = gamepad1.dpad_down;
        prevUp = gamepad1.dpad_up;

        String autoLabel = "Auto (Red)";
        if (OpModeStorage.autonomousIsBlue) {
            autoLabel = "Auto (Blue)";
        }

        String blueLabel = "Blue";
        String redLabel = "Red";

        if (allianceChoice == 0) {
            autoLabel += " <";
        } else if (allianceChoice == 1) {
            blueLabel += " <";
        } else {
            redLabel += " <";
        }

        // Select the alliance.
        if (allianceChoice == 0) {
            isBlue = OpModeStorage.autonomousIsBlue;
        } else if (allianceChoice == 1) {
            isBlue = true;
        } else {
            isBlue = false;
        }

        visionAim.setAlliance(isBlue); // Add this.

        telemetry.addLine(autoLabel);
        telemetry.addLine(blueLabel);
        telemetry.addLine(redLabel);
        telemetry.update();
    }

    @Override
    public void start() {

        // Select the alliance.
        if (allianceChoice == 0) {
            isBlue = OpModeStorage.autonomousIsBlue;
        } else if (allianceChoice == 1) {
            isBlue = true;
        } else {
            isBlue = false;
        }

        if (isBlue) {
            lowerGoalX = BLUE_LOWER_GOAL_X;
            lowerGoalY = BLUE_LOWER_GOAL_Y;
            upperGoalX = BLUE_UPPER_GOAL_X;
            upperGoalY = BLUE_UPPER_GOAL_Y;
        } else {
            lowerGoalX = RED_LOWER_GOAL_X;
            lowerGoalY = RED_LOWER_GOAL_Y;
            upperGoalX = RED_UPPER_GOAL_X;
            upperGoalY = RED_UPPER_GOAL_Y;
        }

        autoAim = new AutoAim(
                follower,
                lowerGoalX, lowerGoalY,
                upperGoalX, upperGoalY,
                SHOOTER_OFFSET
        );



        // Default pose when starting without Auto.
        Pose startPose = new Pose(72, 72, Math.toRadians(90));

        // Only the Auto option uses the saved pose.
        if (allianceChoice == 0 && OpModeStorage.autonomousEndPose != null) {
            startPose = OpModeStorage.autonomousEndPose;
        }

        follower.setPose(startPose);
        follower.update();

        // Avoid changing RPM if a menu button is still held.
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;

        intake.startIntake();
        shooterEnabled = true;

        //power limit
        driveLimited = false;
        limitedForward = limitedStrafe = limitedTurn = 0;

        previousLoopNs = 0;
        loopCount = 0;
        loopMs = averageLoopMs = maxLoopMs = 0;
    }

    @Override
    public void loop() {
        /**
         * Power limiting
         */

        // Loop-time measurement
        long loopStartNs = System.nanoTime();

        double dt = previousLoopNs == 0
                ? 0.0
                : (loopStartNs - previousLoopNs) / 1e9;

        if (previousLoopNs != 0) {
            loopMs = dt * 1000.0;
            loopCount++;
            averageLoopMs += (loopMs - averageLoopMs) / loopCount;
            maxLoopMs = Math.max(maxLoopMs, loopMs);
        }

        previousLoopNs = loopStartNs;

// Avoid a large command jump after a slow loop.
        double slewDt = Math.min(dt, 0.05);

// Reuse the existing power monitor.
        powerMonitor.update();
        double expansionWatts = powerMonitor.getExpansionWatts();

        if (Double.isFinite(expansionWatts)) {
            if (expansionWatts > POWER_LIMIT_W) {
                driveLimited = true;
            } else if (expansionWatts < POWER_RELEASE_W) {
                driveLimited = false;
            }
        }

        double driveScale = driveLimited ? REDUCED_DRIVE_SCALE : 1.0;


        /**
         * Drivetrain and pedro
         */

        // All aim transitions occur before the single follower.update().
        double forward = -gamepad1.left_stick_y;
        double strafe  = -gamepad1.left_stick_x;
        double turn    = -gamepad1.right_stick_x;

        if (Math.abs(forward) < DRIVE_DEADBAND) forward = 0;
        if (Math.abs(strafe) < DRIVE_DEADBAND) strafe = 0;
        if (Math.abs(turn) < DRIVE_DEADBAND) turn = 0;

        boolean driverMoving = forward != 0 || strafe != 0 || turn != 0;

        boolean poseButton = gamepad1.y;
        boolean visionButton = gamepad1.right_bumper;
        boolean newPosePress = poseButton && !prevPoseButton;
        boolean newVisionPress = visionButton && !prevVisionButton;
        prevPoseButton = poseButton;
        prevVisionButton = visionButton;


        if (driverMoving) {
            autoAim.cancel();
            visionAim.cancel();
            aimMode = AimMode.NONE;
        } else if (newVisionPress) {
            // Right bumper wins when both buttons are pressed together.
            autoAim.cancel();
            aimMode = AimMode.VISION;
        } else if (newPosePress) {
            visionAim.cancel();
            if (poseGoalCoordinatesSet()) {
                aimMode = AimMode.POSE;
            } else {
                autoAim.cancel();
                aimMode = AimMode.NONE;
            }
        }

        // Only the selected controller receives an active button.
        // Non-selected controllers also receive input updates so their
        // rising-edge detectors reset before switching back.
        boolean poseAiming = autoAim.update(
                aimMode == AimMode.POSE && poseButton,
                driverMoving || aimMode != AimMode.POSE);
        boolean visionAiming = visionAim.update(
                aimMode == AimMode.VISION && visionButton,
                driverMoving || aimMode != AimMode.VISION);

        if (aimMode == AimMode.POSE && !poseAiming) aimMode = AimMode.NONE;
        if (aimMode == AimMode.VISION && !visionAiming) aimMode = AimMode.NONE;

        if (aimMode == AimMode.NONE) {
            limitedForward = slew(
                    limitedForward, forward, DRIVE_SLEW_RATE, slewDt);

            limitedStrafe = slew(
                    limitedStrafe, strafe, DRIVE_SLEW_RATE, slewDt);

            limitedTurn = slew(
                    limitedTurn, turn, TURN_SLEW_RATE, slewDt);

            follower.manual(new DrivePowers(
                    limitedForward * driveScale,
                    limitedStrafe * driveScale,
                    limitedTurn * driveScale));
        } else {
            limitedForward = limitedStrafe = limitedTurn = 0;
        }

        follower.update();
        Pose robotPose = follower.pose();

        //tracking.update(robotPose.x(), robotPose.y(), robotPose.heading());
        // Math.toDegrees() is a built-in java method

        /*
        need OpModeStorage.autonomousEndPose = follower.pose(); in auto to record pose to transition
         */

        /**
         * Intake Subsystem
         */
        boolean a1 = gamepad1.a;
        if (a1 && !prevA) intakeOn = !intakeOn;
        prevA = a1;

        //main code here moved below shooter

        /**
         * Shooter Subsystem
         */
        // Toggle shooter using X
        boolean x1 = gamepad1.x;

        if (x1 && !prevX) {
            shooterEnabled = !shooterEnabled;
        }

        prevX = x1;
        // Manual RPM remains independent of automatic RPM, avoiding cumulative
        // compensation. D-pad changes are ignored while automatic RPM owns it.
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        if (!SOTM_RPM_ENABLED) {
            if (up && !prevUp) manualRpm = Math.min(MAX_RPM, manualRpm + RPM_STEP);
            if (down && !prevDown) manualRpm = Math.max(MIN_RPM, manualRpm - RPM_STEP);
        }
        prevUp = up;
        prevDown = down;

        boolean shotPermitted = true;
        if (SOTM_RPM_ENABLED) {
            // Do not mix pose-selected distance with a different vision-selected goal.
            shotPermitted = false;
            shotSolution = null;
            if (aimMode == AimMode.VISION) {
                sotmStatus = "RPM mode requires pose target; vision active";
            } else if (shotTable != null) {
                // Cached field velocity from the SAME follower update as robotPose.
                // No extra Pinpoint/Pedro update. Acceleration is zero for v1.
                Velocity motion = follower.velocity();
                boolean lower = robotPose.y() < FIELD_MIDPOINT_Y;
                shotSolution = SOTMMath.solve(
                        robotPose.x(), robotPose.y(), robotPose.heading(),
                        motion.vx, motion.vy, 0.0, 0.0,
                        lower ? lowerGoalX : upperGoalX,
                        lower ? lowerGoalY : upperGoalY,
                        SHOT_RELEASE_DELAY_SECONDS, shotTable,
                        Math.min(MAX_RPM, ShooterSubsystemFF.MAX_RPM));
                sotmStatus = shotSolution.status;
                shotPermitted = shotSolution.valid;
            }
            shooter.setTargetRpm(shotPermitted ? shotSolution.targetRpm : 0.0);
        } else {
            shooter.setTargetRpm(manualRpm);
        }

        boolean physicalBumper = gamepad1.left_bumper;
        long now = System.nanoTime();

// Detect a new physical press
        if (physicalBumper && !prevShootBumper) {
            bumperActiveUntilNs = now + MIN_BUMPER_NS;
            feedStartNs = now + 300_000_000L;
            shootBoostStartNs = 0;
        }

// Treat bumper as held for at least 1 second
        boolean shootBumper =
                physicalBumper || now < bumperActiveUntilNs;

// Detect the end of the effective bumper hold
        if (!shootBumper && prevEffectiveBumper) {
            intakeOn = true;
            feedStartNs = 0;
            transferResumeNs = now + 500_000_000L;
        }

        prevShootBumper = physicalBumper;
        prevEffectiveBumper = shootBumper;

        boolean waitingToFeed = shootBumper && now < feedStartNs;

// Open the stopper immediately.
        if ((shootBumper || gamepad1.b) && shotPermitted) {
            stopper.on();
        } else {
            stopper.off();
        }

// Left bumper takes priority over B.
        if (SOTM_RPM_ENABLED && !shotPermitted && (shootBumper || gamepad1.b)) {
            intake.off();
        } else if (shootBumper) {
            intakeOn = true;

            if (waitingToFeed) {
                intake.off();
            } else {
                intake.on(1); // Slow speed
            }

        } else if (now < transferResumeNs) {
            // Keep transfer off for 0.2s after bumper ends
            intake.off();

        } else if (intakeOn) {
            if (gamepad1.b) {
                intake.on(1); // Slow mode
            } else {
                intake.on();  // Normal speed
            }

        } else {
            intake.off();
        }

// Start the shooter boost when feeding actually begins.
        boolean boostActive = SHOOT_BOOST_ENABLED
                && shootBumper
                && !waitingToFeed
                && shooterEnabled
                && shooter.getTargetRpm() > 0.0;

        double addedPower = 0.0;

        if (boostActive) {
            if (shootBoostStartNs == 0) {
                shootBoostStartNs = now;
            }

            double elapsedSeconds = (now - shootBoostStartNs) / 1e9;

            addedPower = Math.min(
                    MAX_SHOOT_BOOST,
                    elapsedSeconds * BOOST_PER_SECOND
            );
        } else {
            shootBoostStartNs = 0;
        }

        shooter.update(shooterEnabled && shotPermitted, addedPower);

        //light subsystem
        light.update(shooter);

        /**
         * Telemetry
         */
        //robot pose
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Heading deg", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Aim mode", aimMode);
        telemetry.addData("Pose aim configured", poseGoalCoordinatesSet());
        telemetry.addData("Vision status", visionAim.getStatus());
        telemetry.addData("Vision correction deg", visionAim.getCommandedCorrectionDegrees());
        telemetry.addData("Vision error deg", visionAim.getHeadingErrorDegrees());
        telemetry.addData("Vision aligned <=2deg", visionAim.isAligned(2.0));

        VisionSubsystem.AimObservation obs = visionAim.getLastObservation();
        if (obs != null) {
            telemetry.addData("Vision CELL", obs.goal);
            telemetry.addData("Tags audience/far", "%d / %d", obs.audienceCount, obs.farCount);
            telemetry.addData("Selected tag IDs", obs.visibleIds);
            telemetry.addData("Tag vec F/L/U (m)", "%.2f / %.2f / %.2f",
                    obs.forwardM, obs.leftM, obs.upM);
        }

        telemetry.addData("SOTM RPM status", sotmStatus);
        if (shotSolution != null && shotSolution.valid) {
            telemetry.addData("SOTM effective distance in", shotSolution.effectiveDistanceInches);
            telemetry.addData("SOTM flight seconds", shotSolution.flightSeconds);
            telemetry.addData("SOTM virtual goal", "%.2f / %.2f",
                    shotSolution.virtualGoalX, shotSolution.virtualGoalY);
            telemetry.addData("SOTM required relative aim deg (NOT applied)",
                    Math.toDegrees(shotSolution.turretAngleRadians));
        }
        telemetry.addData("Shooter Enabled", shooterEnabled);
        telemetry.addData("Target RPM", shooter.getTargetRpm());
        telemetry.addData("Current RPM", shooter.getVelocityRpm());
        telemetry.addData("Ready", shooter.isReady());

        telemetry.addData("Boost enabled", SHOOT_BOOST_ENABLED);
        telemetry.addData("Added power", "%.3f", addedPower);

        telemetry.addData("LIVE kP", ShooterSubsystemFF.kP);
        telemetry.addData("LIVE kI", ShooterSubsystemFF.kI);
        telemetry.addData("LIVE kD", ShooterSubsystemFF.kD);
        telemetry.addData("LIVE kV", ShooterSubsystemFF.kV);
        telemetry.addData("LIVE kS", ShooterSubsystemFF.kS);

        telemetry.addData("Motor Power Command", shooter.getPowerCmd());
        telemetry.addData("Shooter Target RPM", shooter.getTargetRpm());
        telemetry.addData("Shooter Actual RPM", shooter.getVelocityRpm());

        /*
        //turret
        telemetry.addData("Target half", tracking.getSelectedHalf());
        telemetry.addData("Target distance (in)", tracking.getDistanceInches());

        telemetry.addData("Requested aim (deg)",
                Math.toDegrees(tracking.getRequestedAngleRadians()));

        telemetry.addData("Measured turret (deg)",
                Math.toDegrees(turret.getAngleRadians()));

        telemetry.addData("Turret state", turret.getState());
        telemetry.addData("Turret aligned", tracking.isAligned());
        */

        telemetry.addData("Expansion power W", "%.1f", expansionWatts);
        telemetry.addData("Drive limited", driveLimited);
        telemetry.addData("Drive scale", "%.2f", driveScale);

        telemetry.addData("Loop ms", "%.2f", loopMs);
        telemetry.addData("Loop average ms", "%.2f", averageLoopMs);
        telemetry.addData("Loop max ms", "%.2f", maxLoopMs);

        telemetry.update();


    }

    private static double slew(
            double current, double target, double rate, double dt) {

        // Releasing the stick immediately zeros this axis's command.
        if (target == 0.0) return 0.0;

        double maxChange = rate * dt;

        return current + Math.max(
                -maxChange,
                Math.min(maxChange, target - current));
    }


    private boolean poseGoalCoordinatesSet() {
        return Double.isFinite(lowerGoalX)
                && Double.isFinite(lowerGoalY)
                && Double.isFinite(upperGoalX)
                && Double.isFinite(upperGoalY);
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.stop();
        if (autoAim != null) autoAim.cancel();
        if (visionAim != null) visionAim.cancel();
        if (vision != null) vision.stop();
    }

}
//lexihere!