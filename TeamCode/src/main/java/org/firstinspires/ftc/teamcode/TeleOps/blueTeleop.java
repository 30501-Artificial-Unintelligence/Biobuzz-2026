package org.firstinspires.ftc.teamcode.TeleOps;


import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.pedropathing.follower.Follower;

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
import org.firstinspires.ftc.teamcode.utils.AutoAimVision;
import org.firstinspires.ftc.teamcode.utils.PowerMonitor;


@Configurable
@TeleOp(name = "Teleop")
public class blueTeleop extends OpMode {
    public static volatile boolean DISABLE_TURRET = false;
    private boolean turretDisabled;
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
    private boolean manualLoaded, loadTriggerDown;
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

    private boolean aimEnabled, previousToggle, previousHome, requireFeedRelease;
    private String homeSource = "Reed";

    // Panels settings in motor shaft RPM. Share one intake target across
    // loaded, opening and shooting so the intake never restarts mid-burst.
    public static volatile double TRANSFER_INTAKE_RPM = 2860.0;
    public static volatile double TRANSFER_FEED_RPM = 2200.0;
    private static final long STOPPER_OPEN_NS = 300_000_000L;

    // Panels tuning. Rate is power per second at full intake command.
    public static volatile boolean SHOOT_BOOST_ENABLED = true;
    public static volatile double BOOST_PER_SECOND = 0.5;
    public static volatile double MAX_SHOOT_BOOST = 0.08;
    private long shootBoostStartNs = 0;
    private double boostSeconds, boostScale;
    private boolean prevShootBumper = false;
    private long feedStartNs = 0;
    private long transferResumeNs = 0;
    private long bumperActiveUntilNs = 0;
    private static final long MIN_BUMPER_NS = 1_000_000_000L;
    private boolean prevEffectiveBumper = false;


    private String turretStatus;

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

        shooter.setTargetRpm(DEFAULT_RPM);
        stopper.off();

        powerMonitor = new PowerMonitor(hardwareMap);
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

        visionAim.setAlliance(isBlue);
        telemetry.addData("Ball sensor", intake.ballStatus());
        telemetry.addData("Disable turret", DISABLE_TURRET);
        telemetry.addLine("When enabled, Start homes CW unless a saved home is valid. Keep rotation clear.");

        telemetry.addLine("RT toggles manual LOADED while collecting. A stops intake. Shooting clears override.");
        telemetry.addLine("D-pad right toggles turret aim (starts OFF). Left rehomes. SOTM OFF.");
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

        // Use the final alliance selection, including Auto, before building targets.
        visionAim.setAlliance(isBlue);
        try {
            turret = TurretSubsystem.withCalibratedHome(hardwareMap);
            tracking = new TurretTracking(turret,
                    new TurretTracking.Target(lowerGoalX, lowerGoalY),
                    new TurretTracking.Target(upperGoalX, upperGoalY),
                    FIELD_MIDPOINT_Y);
        } catch (IllegalArgumentException ex) {
            turretStatus = ex.getMessage();
        }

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

        previousToggle = gamepad1.dpad_right;
        previousHome = gamepad1.dpad_left;
        aimEnabled = false;
        turretDisabled = DISABLE_TURRET;
        if (tracking != null && !turretDisabled && turret.resumeAutoHome()) homeSource = "Saved home";
        manualLoaded = false;
        loadTriggerDown = gamepad1.right_trigger > 0.25;
        intake.collectWithLoadedIntake(transferRpm(TRANSFER_INTAKE_RPM));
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

        Velocity motion = follower.velocity();
        boolean toggle = gamepad1.dpad_right && !previousToggle;
        boolean rehome = gamepad1.dpad_left && !previousHome;
        previousToggle = gamepad1.dpad_right;
        previousHome = gamepad1.dpad_left;
        boolean turretAllowsFeed = false;
        if (tracking != null) {
            if (DISABLE_TURRET != turretDisabled) {
                turretDisabled = DISABLE_TURRET;
                aimEnabled = false;
                tracking.stop();
                cancelPendingFeed();
                rehome = !turretDisabled;
            }
            if (turretDisabled) {
                turretAllowsFeed = true; // explicit Panels manual override
            } else {
                if (rehome) {
                    homeSource = "Reed";
                    turret.requestHome();
                    cancelPendingFeed();
                }
                if (toggle) {
                    aimEnabled = !aimEnabled;
                    cancelPendingFeed();
                }
                if (aimEnabled) {
                    tracking.update(robotPose.x(), robotPose.y(), robotPose.heading());
                    turretAllowsFeed = tracking.isAligned();
                } else {
                    turret.idleHomed();
                    turretAllowsFeed = turret.isHomed() && turret.isStill();
                }

            }
        }

        /**
         * Intake Subsystem
         */
        boolean a1 = gamepad1.a;
        if (a1 && !prevA) {
            intakeOn = !intakeOn;
            if (!intakeOn) cancelPendingFeed();
        }
        prevA = a1;

        // Hysteresis prevents a partial press from toggling repeatedly.
        boolean loadPressed = !loadTriggerDown && gamepad1.right_trigger >= 0.65;
        if (loadPressed) loadTriggerDown = true;
        if (gamepad1.right_trigger <= 0.25) loadTriggerDown = false;

        /**
         * Shooter Subsystem
         */
        // Toggle shooter using X
        boolean x1 = gamepad1.x;

        if (x1 && !prevX) {
            shooterEnabled = !shooterEnabled;
        }

        prevX = x1;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        if (up && !prevUp) shooter.setTargetRpm(Math.min(MAX_RPM, shooter.getTargetRpm() + RPM_STEP));
        if (down && !prevDown) shooter.setTargetRpm(Math.max(MIN_RPM, shooter.getTargetRpm() - RPM_STEP));
        prevUp = up;
        prevDown = down;

        if (!gamepad1.left_bumper && !gamepad1.b) requireFeedRelease = false;
        boolean physicalBumper = gamepad1.left_bumper && !requireFeedRelease;
        boolean bFeed = gamepad1.b && !requireFeedRelease;
        long now = System.nanoTime();

        if (physicalBumper && !prevShootBumper) {
            bumperActiveUntilNs = now + MIN_BUMPER_NS;
        }
        boolean shootBumper = physicalBumper || now < bumperActiveUntilNs;
        if (!shootBumper && prevEffectiveBumper) {
            intakeOn = true;
            transferResumeNs = now + 500_000_000L;
        }
        prevShootBumper = physicalBumper;
        prevEffectiveBumper = shootBumper;

        if (shootBumper) intakeOn = true;
        boolean canFeed = shooterEnabled && intakeOn;
        boolean openStopper = canFeed && (shootBumper || bFeed);
        double transferIntake = transferRpm(TRANSFER_INTAKE_RPM);
        double transferFeed = transferRpm(TRANSFER_FEED_RPM);
        boolean feeding = false;
        String transferState;

        if (!intakeOn || openStopper) manualLoaded = false;
        if (openStopper) {
            if (feedStartNs == 0) {
                // Stop the collection feed before opening, including on B.
                intake.setRpms(transferIntake, 0);
                stopper.on();
                feedStartNs = System.nanoTime() + STOPPER_OPEN_NS;
            } else {
                feeding = now >= feedStartNs;
                intake.setRpms(transferIntake, feeding ? transferFeed : 0);
            }
            transferState = feeding ? "SHOOTING" : "OPENING";
        } else {
            feedStartNs = 0;
            stopper.off();
            if (!intakeOn || (shootBumper && !shooterEnabled)) {
                intake.off();
                transferState = "IDLE";
            } else if (now < transferResumeNs) {
                // Keep the existing post-LB feed pause without stopping the intake.
                intake.setRpms(transferIntake, 0);
                transferState = "RECOVERING";
            } else {
                if (loadPressed) manualLoaded = !manualLoaded;
                intake.collectWithLoadedIntake(transferIntake, manualLoaded);
                transferState = manualLoaded ? "LOADED (manual)"
                        : intake.isLoaded() ? "LOADED" : "COLLECTING";
            }
        }

        double addedPower = updateShootBoost(now, feeding && turretAllowsFeed
                && shooter.getTargetRpm() > 0.0, intake.getIntakeTargetRpm(), intake.getFeedTargetRpm());
        shooter.update(shooterEnabled, addedPower);

        // Purple means the flywheel is ready but the turret is not aligned.
        if (shooter.isReady() && !turretAllowsFeed) light.setPurple();
        else light.update(shooter);

        /**
         * Telemetry
         */
        telemetry.addData("SOTM", "OFF");
        if (requireFeedRelease) telemetry.addLine("Release LB and B before feeding");
        if (motion != null) telemetry.addData("Field vx / vy (in/s)", "%.2f / %.2f", motion.vx, motion.vy);
        if (aimEnabled) telemetry.addData("Real goal distance (in)", "%.2f", tracking.getDistanceInches());
        if (tracking == null) {
            telemetry.addData("Turret disabled", turretStatus);
        } else if (turretDisabled) {
            telemetry.addData("Turret", "PWM OFF - manual aim");
        } else {
            telemetry.addData("Turret / home", "%s / %s / %s", turret.getState(),
                    homeSource, turret.isHomed() ? "READY" : "NOT READY");
            telemetry.addData("Aim (D-pad right)", aimEnabled ? "ON" : "OFF");
            telemetry.addLine("D-pad left rehomes. Keep rotation clear.");
            telemetry.addData("Turret measured (deg)", "%.1f", turret.getAngleDegrees());
            if (aimEnabled) telemetry.addData("Turret requested (deg)", "%.1f",
                    Math.toDegrees(tracking.getRequestedAngleRadians()));
            telemetry.addData("Turret error (deg) / power", "%.2f / %.3f", turret.getErrorDegrees(), turret.getPower());
            telemetry.addData("Turret encoder ticks", turret.getTicks());
            if (!turret.getFault().isEmpty()) telemetry.addData("Turret stopped - left to rehome", turret.getFault());
            else if (!turret.getWarning().isEmpty()) telemetry.addData("Turret warning", turret.getWarning());
        }
        telemetry.addData("Turret allows feed", turretAllowsFeed);
        telemetry.addData("Transfer state", transferState);
        telemetry.addData("Intake actual / target RPM", "%.0f / %.0f",
                intake.getIntakeRpm(), intake.getIntakeTargetRpm());
        telemetry.addData("Ball sensor", intake.ballStatus());
        if (intake.isCollecting()) {
            telemetry.addData("Feed RPM / open-loop power", "%.0f / %.2f",
                    intake.getFeedRpm(), intake.getFeedPower());
        } else {
            telemetry.addData("Feed actual / target RPM", "%.0f / %.0f",
                    intake.getFeedRpm(), intake.getFeedTargetRpm());
        }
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

        telemetry.addData("Shooter Enabled", shooterEnabled);
        telemetry.addData("Target RPM", shooter.getTargetRpm());
        telemetry.addData("Current RPM", shooter.getVelocityRpm());
        telemetry.addData("Shooter ready", shooter.isReady());
        telemetry.addData("Feed permitted", canFeed);

        telemetry.addData("Boost enabled", SHOOT_BOOST_ENABLED);
        telemetry.addData("Boost seconds / intake scale / requested power", "%.3f / %.2f / %.3f",
                boostSeconds, boostScale, addedPower);

        telemetry.addData("LIVE kP", ShooterSubsystemFF.kP);
        telemetry.addData("LIVE kI", ShooterSubsystemFF.kI);
        telemetry.addData("LIVE kD", ShooterSubsystemFF.kD);
        telemetry.addData("LIVE kV", ShooterSubsystemFF.kV);
        telemetry.addData("LIVE kS", ShooterSubsystemFF.kS);

        telemetry.addData("Motor Power Command", shooter.getPowerCmd());
        telemetry.addData("Shooter Target RPM", shooter.getTargetRpm());
        telemetry.addData("Shooter Actual RPM", shooter.getVelocityRpm());

        telemetry.addData("Expansion power W", "%.1f", expansionWatts);
        telemetry.addData("Drive limited", driveLimited);
        telemetry.addData("Drive scale", "%.2f", driveScale);

        telemetry.addData("Loop ms", "%.2f", loopMs);
        telemetry.addData("Loop average ms", "%.2f", averageLoopMs);
        telemetry.addData("Loop max ms", "%.2f", maxLoopMs);

        telemetry.update();


    }

    private static double transferRpm(double rpm) {
        return Double.isFinite(rpm) ? Math.max(0.0, Math.min(MAX_RPM, rpm)) : 0.0;
    }

    private double updateShootBoost(long now, boolean active, double intakeRpm, double feedRpm) {
        double rate = BOOST_PER_SECOND;
        double cap = MAX_SHOOT_BOOST;
        if (!active || !SHOOT_BOOST_ENABLED || !Double.isFinite(intakeRpm) || intakeRpm <= 0
                || !Double.isFinite(feedRpm) || feedRpm <= 0 || !Double.isFinite(rate) || rate <= 0
                || !Double.isFinite(cap) || cap <= 0) {
            shootBoostStartNs = 0;
            boostSeconds = boostScale = 0.0;
            return 0.0;
        }
        if (shootBoostStartNs == 0) shootBoostStartNs = now;
        boostSeconds = (now - shootBoostStartNs) / 1e9;
        // Rollers use setVelocity. Normalize the upstream setpoint like TransferTest.
        boostScale = Math.min(1.0, intakeRpm / 6000.0);
        return Math.min(Math.min(cap, 1.0), boostSeconds * boostScale * rate);
    }

    private void cancelPendingFeed() {
        requireFeedRelease = gamepad1.left_bumper || gamepad1.b;
        prevShootBumper = prevEffectiveBumper = false;
        bumperActiveUntilNs = feedStartNs = shootBoostStartNs = 0;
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
        if (tracking != null) tracking.stop();
        if (intake != null) intake.off();
        if (stopper != null) stopper.off();
        if (shooter != null) shooter.stop();
        if (autoAim != null) autoAim.cancel();
        if (visionAim != null) visionAim.cancel();
        if (vision != null) vision.stop();
    }

}
//lexihere!
