package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants_New;

@TeleOp(name = "Studio Teleop", group = "Competition-ready")
public class StudioTeleop extends OpMode {
    private static final String CAMERA_NAME = "webcam 1";

    // ---- Vision / localization (BioBuzz AprilTag clusters) ----
    // BioBuzz field has 16 AprilTags total in 4 clusters (2 per RED/BLUE hive, 4 tags per cluster).
    // GoalTagVision uses cluster detections (not lone tags) to get a field-corrected robot pose.
    // This relocalizes Pedro/Pinpoint to reduce dead-wheel encoder drift over time.
    private static final boolean USE_VISION_LOCALIZATION = true;
    // Legacy camera aim/launch flow (right-stick aim). Kept off unless tuning vision aim.
    private static final boolean USE_APRILTAG_AIM = false;
    private static final GoalTagVision.Alliance DEFAULT_ALLIANCE = GoalTagVision.Alliance.RED;

    // ---- Launch controls (hold) ----
    // Left stick: navigate to the closest valid launch position, then shoot.
    // Left bumper + A/B/X/Y or d-pad: navigate to that exact valid position, then shoot.
    // Right stick: legacy AprilTag aim mode, only active when USE_APRILTAG_AIM is true.
    private static final PoseFactory POSES = PoseFactory.degrees();

    private static final long GOAL_TAG_MAX_AGE_MS = 500;

    // Re-localize from a fresh tag whenever one is visible.
    private static final long LOCALIZATION_MAX_AGE_MS = 500;
    // Ignore tiny tag/odometry disagreement to reduce jitter.
    private static final double RELOCALIZE_POSITION_THRESHOLD_IN = 2.0;
    private static final double RELOCALIZE_HEADING_THRESHOLD_DEG = 4.0;

    private static final double AIM_DISTANCE_IN = 54.0;
    private static final double AIM_POSITION_TOLERANCE_IN = 2.0;
    private static final double AIM_HEADING_TOLERANCE_DEG = 4.0;
    private static final long AIM_SETTLE_MS = 150;
    private static final long AIM_TIMEOUT_MS = 25000;

    // ---- Shooter / launch sequence tuning (mirrors StudioAutoSlantShort) ----
    private static final double FLYWHEEL_VELOCITY = 1020.0;
    private static final int BALLS_TO_SHOOT = 4;
    private static final double SHOOT_VELOCITY_TOLERANCE = 10.0;
    private static final double SHOOT_FEED_POWER = -0.5;
    private static final double RUBBER_POWER = -0.5;
    private static final double FLYWHEEL_DROP_THRESHOLD = 100.0;
    private static final long MIN_SPINUP_MS = 250;
    private static final double AT_SPEED_LOOPS = 0;
    private static final long STEP_TIMEOUT_MS = 5000;
    private static final long BALL_FEED_TIMEOUT_MS = 3000;
    private static final long SHOOT_TIMEOUT_MS = 20000;
    //Optimal Shooting Positions


    // ---- Valid launch positions ----
    // The left-stick launchMode navigates to whichever of these is closest to the
    // robot.  Dedicated controls always navigate to their exact position.
    // "Start" tolerance is the lax gate for when launching is reasonable.
    // "Target" tolerance is the tight deadband for actively driving to the dot.
    private static final double LAUNCH_START_POSITION_TOLERANCE_IN = 0.5;
    private static final double LAUNCH_START_HEADING_TOLERANCE_DEG = 0.1;
    private static final double LAUNCH_TARGET_POSITION_TOLERANCE_IN = 0.5;
    private static final double LAUNCH_TARGET_HEADING_TOLERANCE_DEG = 0.1;

    // AprilTag aiming is intentionally disabled until the vision pipeline is
    // tuned.  Flip USE_APRILTAG_AIM to true to put the old camera-based aim mode back into
    // the control flow; launchMode itself never uses the camera.

    private static final ValidLaunchPosition[] VALID_LAUNCH_POSITIONS = {
            new ValidLaunchPosition("left1", POSES.of(21.9,14.5,57.00)),
            new ValidLaunchPosition("right2", POSES.of(94.3,25.7,140.4)),
            new ValidLaunchPosition("invRight1", POSES.of( 93.75,119.23,213.86)),
            new ValidLaunchPosition("invLeft2", POSES.of(17.64,116.68,336.00)),

    };

    private static final class ValidLaunchPosition {
        final String name;
        final Pose pose;

        ValidLaunchPosition(String name, Pose pose) {
            this.name = name;
            this.pose = pose;
        }
    }


    // Configuration Hardware

    private DcMotor feedToFlyWheel;
    private DcMotorEx FlyWheel;
    private DcMotor intakeWheel;
    private CRServo leftIntake;
    private CRServo rightIntake;
    private DcMotor rubber;
    private Follower follower;
    private GoalTagVision vision;

    private Servo flowerIntake;

    private double targetFlyWheelVelocity = FLYWHEEL_VELOCITY;
    private double LOCK = 1;

    private boolean SPIN = false;
    private boolean wasAPressed = false;
    private boolean wasRightBumperPressed = false;

    // ---- Flower intake toggle (right stick button) ----
    private boolean flowerIntakeOpen = false;
    private boolean wasFlowerButtonPressed = false;

    // ---- Vision state ----
    private GoalTagVision.Alliance alliance = DEFAULT_ALLIANCE;
    private boolean wasAllianceLeftPressed = false;
    private boolean wasAllianceRightPressed = false;
    private GoalTagVision.RobotFieldPose lastVisionPose;
    private GoalTagVision.GoalTarget allianceUpSide;
    private String allianceUpSideStatus = "No alliance hive cluster seen";
    private String visionLocalizationStatus = "Vision localization disabled";

    // ---- Launch mode state ----
    private enum LaunchState {
        IDLE,
        NAVIGATING,
        VERIFYING_GOAL,
        SHOOTING
    }

    private boolean launchMode = false;
    private LaunchState launchState = LaunchState.IDLE;
    private boolean wasLaunchButtonPressed = false;
    private boolean wasShootTriggerPressed = false;
    private boolean shootTriggerHeld = false;
    private boolean shootRequiresTriggerHeld = false;
    private GoalTagVision.GoalTarget launchTarget;
    private String launchStatus = "Idle";
    private ValidLaunchPosition activeLaunchPosition;
    private ValidLaunchPosition dedicatedLaunchPosition;
    // The Ivy-based shoot command scheduled by the launch sequence, if any.
    private Command launchSequenceCommand;
    // Prevents a completed launch from immediately restarting while the button
    // is still held.  Cleared when every launch trigger is released.
    private boolean suppressLaunchUntilRelease = false;
    private long navigationStartMs;
    private long arrivalStartMs;
    private long settledSinceMs;
    private boolean hasVisionPose = false;
    private boolean poseCorrectedThisLoop = false;

    // ---- Aim mode state (hold left/right stick) ----
    // Left stick: perpendicular to hive, 54" away. Right stick: face hive/tag, 54" away.
    private boolean aimMode = false;
    private boolean aimPerpendicular = false;
    private boolean wasAimButtonPressed = false;
    private long aimStartMs;
    private long aimSettledSinceMs = -1;
    private String aimStatus = "Idle";
    private GoalTagVision.GoalTarget aimTarget;
    private boolean hasAimTag = false;
    private double aimTagX;
    private double aimTagY;
    private String aimTagLabel = "";
    private double aimTagRangeIn = Double.NaN;
    private double aimTagBearingDeg = Double.NaN;
    // PIDF Coefficients
    private double P = 180.000;

    private double F = 18.1579;

    // ---- shoot() runtime state (mirrors StudioAutoSlantShort) ----
    private int ballLaunch;
    private int atSpeedCount;
    private long shootStartMs;
    private long stepStartMs;
    private long feedStartMs;
    private double peakVelocity;
    private boolean feeding;
    private boolean shootAborted;

    /**
     * This function is executed when this Op Mode is selected from the Driver Station.
     */
    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants_New.create(hardwareMap);

        //CHANGE THIS AFTER TESTING
       follower.setPose(OpModeStorage.autonomousEndPose);

        if (USE_VISION_LOCALIZATION || USE_APRILTAG_AIM) {
            vision = new GoalTagVision(hardwareMap, CAMERA_NAME);
        } else {
            vision = null;
        }

        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        rubber = hardwareMap.get(DcMotor.class, "rubber");
        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");
        flowerIntake = hardwareMap.get(Servo.class, "flowerIntake");

        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
        intakeWheel.setDirection(DcMotor.Direction.REVERSE);

        if (vision != null) {
            launchStatus = vision.isAvailable() ? "Ready (vision enabled)" : "Camera unavailable: " + vision.getError();
            visionLocalizationStatus = vision.isAvailable() ? "Ready" : "Camera unavailable";
        } else {
            launchStatus = "Ready (vision disabled)";
            visionLocalizationStatus = "Disabled";
        }

        //Flywheel PIDF Coefficients Integration
        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        FlyWheel.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        FlyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FlyWheel.setDirection(DcMotorSimple.Direction.FORWARD);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P,0,0,F);
        FlyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        // Run intake, flywheel, and rubber for the entire teleop.
        intakeWheel.setPower(-1);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
        rubber.setPower(RUBBER_POWER);
    }

    @Override
    public void init_loop() {
        handleAllianceSelection();

        if (vision != null && vision.isAvailable()) {
            lastVisionPose = vision.getRobotPose(LOCALIZATION_MAX_AGE_MS);
            allianceUpSide = findAllianceUpSide();
            allianceUpSideStatus = describeAllianceUpSide();
        } else if (vision != null) {
            visionLocalizationStatus = "Camera unavailable: " + vision.getError();
        }

        telemetry.addData("Alliance (dpad left/right)", alliance);
        telemetry.addData("Vision", vision == null ? "disabled" : (vision.isAvailable() ? CAMERA_NAME : "unavailable"));
        telemetry.addData("Vision localization", USE_VISION_LOCALIZATION);
        telemetry.addData("AprilTag aim", USE_APRILTAG_AIM);
        telemetry.addData("Alliance hive side UP", allianceUpSideStatus);
        if (lastVisionPose != null) {
            telemetry.addData("Vision pose", "%.1f, %.1f, %.1f (%s tilt %.1f)",
                    lastVisionPose.pedroX(), lastVisionPose.pedroY(), lastVisionPose.pedroHeadingDeg(),
                    lastVisionPose.label, lastVisionPose.hiveTiltDeg);
        }
        telemetry.update();
    }

    @Override
    public void loop() {
        handleShootTrigger();
        handleLaunchButton();

        boolean shooting = launchSequenceCommand != null && launchSequenceCommand.isScheduled();
        poseCorrectedThisLoop = false;

        if (shooting) {
            launchState = LaunchState.SHOOTING;
            // Shoot command controls feed/rubber; keep drivetrain stopped.
            follower.stop();
            // Keep localization updated even while shooting if a cluster is visible.
            if (USE_VISION_LOCALIZATION) {
                poseCorrectedThisLoop = relocalizeFromVision();
            } else {
                refreshVisionState();
            }
        } else if (launchMode) {
            // Launch/orient mode relies on Pedro pose; keep it corrected against dead-wheel drift.
            if (USE_VISION_LOCALIZATION) {
                poseCorrectedThisLoop = relocalizeFromVision();
            } else {
                refreshVisionState();
            }
            updateLaunchMode();
        } else {
            handleAimButton();

            if (aimMode) {
                // Only perpendicular mode uses absolute field localization.
                // Face-tag mode is purely camera range/bearing based (no field-pose correction).
                if (aimPerpendicular && USE_VISION_LOCALIZATION) {
                    poseCorrectedThisLoop = relocalizeFromVision();
                } else {
                    refreshVisionState();
                }
                updateAimMode();
            } else {
                // Normal manual driving: relocalize whenever a fresh BioBuzz cluster is visible.
                if (USE_VISION_LOCALIZATION) {
                    poseCorrectedThisLoop = relocalizeFromVision();
                } else {
                    refreshVisionState();
                }
                runManualControl();
            }
        }

        // Keep intake, flywheel, and rubber running for the entire teleop.
        intakeWheel.setPower(-1);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
        rubber.setPower(RUBBER_POWER);

        follower.update();
        Scheduler.execute();
        telemetry.addLine("------------");
        telemetry.addData("Position X: ", follower.pose().x());
        telemetry.addData("Position Y: ", follower.pose().y());
        telemetry.addData("Heading: ", Math.toDegrees(follower.pose().heading()));
        telemetry.addLine("-----------");
        reportTelemetry();
    }

    private void runManualControl() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        follower.manual(forward, strafe, turn);
        handleFeedLock();
        handleFlowerIntakeToggle();

        // Intake, flywheel, and rubber run for the entire teleop.
        intakeWheel.setPower(-1);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
        rubber.setPower(RUBBER_POWER);

        // Manual mechanism controls (right trigger is reserved for launch sequence).
        if (gamepad1.left_trigger_pressed) {
            leftIntake.setPower(1);
            rightIntake.setPower(-1);
        } else {
            leftIntake.setPower(0);
            rightIntake.setPower(0);
        }

        if (gamepad1.dpad_up) {
            feedToFlyWheel.setPower(-0.5);
        } else if (gamepad1.dpad_down) {
            feedToFlyWheel.setPower(0.5);
        } else {
            feedToFlyWheel.setPower(LOCK);
        }

        if (gamepad1.dpad_left) {
            flowerIntake.setPosition(0.8);
        }
        if (gamepad1.dpad_right) {
            flowerIntake.setPosition(0.1);
        }
    }

    private void handleFeedLock() {
        boolean isRightBumperPressed = gamepad1.right_bumper;
        if (isRightBumperPressed && !wasRightBumperPressed) {
            LOCK = -LOCK;
            feedToFlyWheel.setPower(LOCK);
        }
        wasRightBumperPressed = isRightBumperPressed;
    }

    /** Toggles flower intake servo between position 0 and 0.8 on right stick button press. */
    private void handleFlowerIntakeToggle() {
        boolean pressed = gamepad1.right_stick_button;
        if (pressed && !wasFlowerButtonPressed) {
            flowerIntakeOpen = !flowerIntakeOpen;
            double position = flowerIntakeOpen ? 0.8 : 0.0;
            flowerIntake.setPosition(position);
        }
        wasFlowerButtonPressed = pressed;
    }

    /** Right trigger holds the launch (shoot) sequence. Release cancels it. */
    private void handleShootTrigger() {
        shootTriggerHeld = gamepad1.right_trigger > 0.5;
        boolean shooting = launchSequenceCommand != null && launchSequenceCommand.isScheduled();

        if (shootTriggerHeld && !wasShootTriggerPressed && !shooting) {
            shootRequiresTriggerHeld = true;
            startLaunchSequence();
        }

        wasShootTriggerPressed = shootTriggerHeld;
    }

    /** Starts the shooting sequence immediately (independent of launch/orient mode). */
    private void startLaunchSequence() {
        if (launchSequenceCommand != null && launchSequenceCommand.isScheduled()) {
            return;
        }

        // Don't fight the orient/aim drive modes while a sequence is active.
        if (launchMode) {
            stopOrientMode("shoot sequence started");
        }
        if (aimMode) {
            cancelAimMode("shoot sequence started");
        }

        launchState = LaunchState.SHOOTING;
        launchTarget = null;
        launchStatus = "Launching (manual trigger)";

        follower.stop();

        // Keep intake, flywheel, and rubber running; gate/feed stay off while spinning up.
        intakeWheel.setPower(-1);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
        rubber.setPower(RUBBER_POWER);
        leftIntake.setPower(0);
        rightIntake.setPower(0);
        feedToFlyWheel.setPower(0);

        launchSequenceCommand = shoot();
        schedule(launchSequenceCommand);
    }

    /**
     * Left stick starts a launch at the closest valid position.  Left bumper
     * plus a face/d-pad button starts a launch at that exact position.  Both are
     * held controls: releasing them exits launch mode.
     */
    private void handleLaunchButton() {
        if (launchState == LaunchState.SHOOTING) {
            return;
        }

        ValidLaunchPosition dedicated = getDedicatedLaunchPosition();
        boolean launchHeld = gamepad1.left_stick_button || dedicated != null;

        if (!launchHeld) {
            if (launchMode) {
                cancelLaunchMode("button released");
            }
            dedicatedLaunchPosition = null;
            suppressLaunchUntilRelease = false;
            wasLaunchButtonPressed = false;
            if (aimMode && aimPerpendicular) {
                cancelAimMode("button released");
            }
            return;
        }

        if (launchMode) {
            // Dedicated controls retarget an active launch immediately.
            if (dedicated != null && dedicated != dedicatedLaunchPosition) {
                beginLaunchMode(dedicated);
            } else if (dedicated == null && dedicatedLaunchPosition != null) {
                // Dedicated control released while the stick is still held:
                // fall back to the closest-position behavior.
                beginLaunchMode(null);
            }
            return;
        }

        if (aimMode) {
            return;
        }

        beginLaunchMode(dedicated);
        wasLaunchButtonPressed = true;
    }

    /**
     * Returns the valid position selected by the left-bumper control chord, or
     * null when no dedicated control is held.  Positions without a chord in the
     * table are reachable only through the left-stick closest-position launch.
     */
    private ValidLaunchPosition getDedicatedLaunchPosition() {
        if (!gamepad1.left_bumper) {
            return null;
        }
        if (gamepad1.a) {
            return findValidLaunchPosition("left1");
        }
        if (gamepad1.b) {
            return findValidLaunchPosition("right2");
        }
        if (gamepad1.x ){
            return findValidLaunchPosition("invRight1");
        }
        if (gamepad1.y) {
            return findValidLaunchPosition("invLeft2");
        }

        return null;
    }

    private static ValidLaunchPosition findValidLaunchPosition(String name) {
        for (ValidLaunchPosition position : VALID_LAUNCH_POSITIONS) {
            if (position.name.equals(name)) {
                return position;
            }
        }
        return null;
    }

    private void beginLaunchMode(ValidLaunchPosition dedicated) {
        long now = System.currentTimeMillis();

        launchMode = true;
        aimMode = false;
        launchState = LaunchState.NAVIGATING;
        dedicatedLaunchPosition = dedicated;
        activeLaunchPosition = dedicated != null
                ? dedicated
                : findClosestValidPosition(follower.pose());
        launchStatus = activeLaunchPosition == null
                ? "No valid launch position"
                : "Orient: navigating to " + activeLaunchPosition.name;
        navigationStartMs = now;
        launchTarget = null;

        follower.stop();
    }

    private void updateLaunchMode() {
        Pose current = follower.pose();

        if (activeLaunchPosition == null) {
            activeLaunchPosition = findClosestValidPosition(current);
        }
        if (activeLaunchPosition == null) {
            cancelLaunchMode("no valid positions");
            return;
        }

        double distance = Math.hypot(
                current.x() - activeLaunchPosition.pose.x(),
                current.y() - activeLaunchPosition.pose.y());
        double headingError = Math.abs(normalizeDegrees(
                Math.toDegrees(current.heading() - activeLaunchPosition.pose.heading())));

        // Orient mode only: go to the nearest/selected valid point and hold there.
        // Launch sequence is triggered separately (right trigger).
        boolean posOk = distance <= LAUNCH_START_POSITION_TOLERANCE_IN;
        boolean headingOk = headingError <= LAUNCH_START_HEADING_TOLERANCE_DEG;
        if (posOk && headingOk) {
            follower.stop();
            launchStatus = String.format("Orient: holding at %s (%.1f in, %.1f deg)",
                    activeLaunchPosition.name, distance, headingError);
        } else {
            driveTowardPose(activeLaunchPosition.pose);
            launchStatus = String.format("Orient: %s (%.1f in, %.1f deg away)",
                    activeLaunchPosition.name, distance, headingError);
        }

        // Keep non-shoot mechanisms in a safe default while orienting.
        leftIntake.setPower(0);
        rightIntake.setPower(0);
        rubber.setPower(RUBBER_POWER);
        feedToFlyWheel.setPower(LOCK);
    }

    /** Robot-centric manual drive toward a field pose (position + heading). */
    private void driveTowardPose(Pose target) {
        Pose current = follower.pose();
        double dx = target.x() - current.x();
        double dy = target.y() - current.y();
        double distance = Math.hypot(dx, dy);

        double heading = current.heading();
        double forwardField = dx;
        double strafeField = dy;
        // Rotate field error into the robot frame.
        double forward = forwardField * Math.cos(heading) + strafeField * Math.sin(heading);
        double strafe = -forwardField * Math.sin(heading) + strafeField * Math.cos(heading);

        if (distance > 1e-6) {
            double speed = clamp(distance * 0.08, 0.18, 1.0);
            forward = (forward / distance) * speed;
            strafe = (strafe / distance) * speed;
        } else {
            forward = 0;
            strafe = 0;
        }

        double headingError = normalizeDegrees(Math.toDegrees(target.heading() - current.heading()));
        double turn = clamp(headingError * 0.03, -0.6, 0.6);

        boolean posStartOk = distance <= LAUNCH_START_POSITION_TOLERANCE_IN;
        boolean headingStartOk = Math.abs(headingError) <= LAUNCH_START_HEADING_TOLERANCE_DEG;

        // If we're close enough in position to start but heading is outside the
        // start gate, pause translation and correct heading first. Strafe-heavy
        // corrections near the target can inject yaw and prevent pos+heading from
        // ever being satisfied on the same loop.
        if (posStartOk && !headingStartOk) {
            forward = 0;
            strafe = 0;
        }

        // Tight target deadband: keep trying to hit the position on the dot.
        if (distance <= LAUNCH_TARGET_POSITION_TOLERANCE_IN) {
            forward = 0;
            strafe = 0;
        }
        if (Math.abs(headingError) <= LAUNCH_TARGET_HEADING_TOLERANCE_DEG) {
            turn = 0;
        } else {
            // Ensure enough authority to overcome static friction near tolerance.
            turn = Math.copySign(Math.max(Math.abs(turn), 0.08), turn);
        }

        follower.manual(forward, strafe, turn);
    }

    private static boolean isWithinLaunchStartTolerance(Pose current, ValidLaunchPosition target) {
        double positionError = Math.hypot(
                current.x() - target.pose.x(),
                current.y() - target.pose.y());
        double headingError = Math.abs(normalizeDegrees(
                Math.toDegrees(current.heading() - target.pose.heading())));
        return positionError <= LAUNCH_START_POSITION_TOLERANCE_IN
                && headingError <= LAUNCH_START_HEADING_TOLERANCE_DEG;
    }

    /** Closest valid position by field-plane distance to the robot. */
    private static ValidLaunchPosition findClosestValidPosition(Pose current) {
        ValidLaunchPosition closest = null;
        double closestDistance = Double.POSITIVE_INFINITY;

        for (ValidLaunchPosition candidate : VALID_LAUNCH_POSITIONS) {
            double distance = Math.hypot(
                    candidate.pose.x() - current.x(),
                    candidate.pose.y() - current.y());
            if (distance < closestDistance) {
                closestDistance = distance;
                closest = candidate;
            }
        }
        return closest;
    }

    private void handleAimButton() {
        if (!USE_APRILTAG_AIM) {
            wasAimButtonPressed = false;
            return;
        }

        boolean pressed = gamepad1.right_stick_button;

        if (!pressed) {
            wasAimButtonPressed = false;
            if (aimMode && !aimPerpendicular) {
                cancelAimMode("button released");
            }
            return;
        }

        if (aimMode || wasAimButtonPressed) {
            return;
        }


        wasAimButtonPressed = true;

        if (vision == null || !vision.isAvailable()) {
            aimStatus = "Camera unavailable";
            return;
        }

        // Right stick: face the tag/hive, 54" away (side shots allowed).
        beginAimMode(false);
    }

    private void beginAimMode(boolean perpendicular) {
        long now = System.currentTimeMillis();

        aimMode = true;
        aimPerpendicular = perpendicular;
        launchState = LaunchState.NAVIGATING;
        aimStartMs = now;
        aimSettledSinceMs = -1;
        hasAimTag = false;
        aimTagLabel = "";
        aimTarget = null;
        hasVisionPose = false;
        aimTagRangeIn = Double.NaN;
        aimTagBearingDeg = Double.NaN;
        aimStatus = perpendicular
                ? "Navigating perpendicular to hive (54\")"
                : "Aiming at hive tag (54\")";

        launchMode = false;
        launchTarget = null;

        follower.stop();

        // Seed from vision now if available; otherwise keep current Pinpoint pose.
        relocalizeFromVision();
        updateAimTargetFromVision();

        if (aimPerpendicular) {
            Pose desired = computeDesiredAimPose();
            if (desired != null) {
                Pose start = follower.pose();
                follower.follow(Paths.line(start, desired).linear(start, desired));
            } else {
                follower.hold(follower.pose());
                aimStatus = "Waiting for goal tag";
            }
        } else {
            // Face-tag mode uses direct range/bearing control (no field-path strafing).
            follower.stop();
            aimStatus = "Waiting for goal tag";
        }
    }

    private void updateAimMode() {
        long now = System.currentTimeMillis();

        // Once the Ivy-based shoot command is running, it drives the sequence.
        if (launchState == LaunchState.SHOOTING) {
            return;
        }

        // Update which tag/goal we are aiming at whenever one is visible.
        updateAimTargetFromVision();

        if (aimPerpendicular) {
            Pose desired = computeDesiredAimPose();
            if (desired == null) {
                aimStatus = "Waiting for goal tag";
                follower.hold(follower.pose());
                if (now - aimStartMs >= AIM_TIMEOUT_MS) {
                    cancelAimMode("no goal tag seen");
                }
                return;
            }

            // Re-anchor path when vision corrected pose or as we refine the target.
            Pose start = follower.pose();
            double distToDesired = start.distance(desired);
            if (poseCorrectedThisLoop || distToDesired > AIM_POSITION_TOLERANCE_IN) {
                follower.follow(Paths.line(start, desired).linear(start, desired));
            }

            double headingError = Math.abs(normalizeDegrees(
                    Math.toDegrees(start.heading() - desired.heading())));
            double rangeToTag = Math.hypot(start.x() - aimTagX, start.y() - aimTagY);
            double rangeError = Math.abs(rangeToTag - AIM_DISTANCE_IN);

            boolean atAim = rangeError <= AIM_POSITION_TOLERANCE_IN
                    && headingError <= AIM_HEADING_TOLERANCE_DEG;

            telemetry.addData("Aim mode type", "PERPENDICULAR");
            telemetry.addData("Aim range (in)", "%.1f", rangeToTag);
            telemetry.addData("Aim range err (in)", "%.1f", rangeError);
            telemetry.addData("Aim heading err (deg)", "%.1f", headingError);

            if (atAim) {
                if (aimSettledSinceMs < 0) {
                    aimSettledSinceMs = now;
                } else if (now - aimSettledSinceMs >= AIM_SETTLE_MS) {
                    follower.stop();
                    follower.hold(desired);
                    GoalTagVision.GoalTarget target = findLaunchGoal();
                    if (target != null) {
                        beginShooting(target);
                    } else if (aimTarget != null) {
                        beginShooting(aimTarget);
                    } else {
                        aimStatus = "At aim pose - verifying goal";
                    }
                    return;
                }
                aimStatus = "Settling at aim pose";
            } else {
                aimSettledSinceMs = -1;
                aimStatus = "Perp to " + aimTagLabel
                        + String.format(" (range %.1f\", err %.1f deg)", rangeToTag, headingError);
            }

            if (now - aimStartMs >= AIM_TIMEOUT_MS) {
                cancelAimMode("aim timeout");
            }
            return;
        }

        // Right stick: face tag and move forward/backward only (no strafe) to reach 54".
        if (aimTarget == null || Double.isNaN(aimTagRangeIn) || Double.isNaN(aimTagBearingDeg)) {
            aimStatus = "Waiting for goal tag";
            follower.manual(0, 0, 0);
            if (now - aimStartMs >= AIM_TIMEOUT_MS) {
                cancelAimMode("no goal tag seen");
            }
            return;
        }

        double rangeError = aimTagRangeIn - AIM_DISTANCE_IN; // + too far, - too close
        double headingError = aimTagBearingDeg; // bearing 0 means facing tag

        telemetry.addData("Aim mode type", "FACE TAG (no strafe)");
        telemetry.addData("Aim range (in)", "%.1f", aimTagRangeIn);
        telemetry.addData("Aim range err (in)", "%.1f", rangeError);
        telemetry.addData("Aim bearing err (deg)", "%.1f", headingError);

        boolean atAim = Math.abs(rangeError) <= AIM_POSITION_TOLERANCE_IN
                && Math.abs(headingError) <= AIM_HEADING_TOLERANCE_DEG;

        if (atAim) {
            follower.manual(0, 0, 0);
            if (aimSettledSinceMs < 0) {
                aimSettledSinceMs = now;
            } else if (now - aimSettledSinceMs >= AIM_SETTLE_MS) {
                follower.stop();
                follower.hold(follower.pose());
                GoalTagVision.GoalTarget target = findLaunchGoal();
                if (target != null) {
                    beginShooting(target);
                } else if (aimTarget != null) {
                    beginShooting(aimTarget);
                } else {
                    aimStatus = "At aim pose - verifying goal";
                }
                return;
            }
            aimStatus = "Settling at aim pose";
            return;
        }

        aimSettledSinceMs = -1;

        double forward = clamp(rangeError * 0.03, -0.35, 0.35);
        double turn = clamp(headingError * 0.015, -0.25, 0.25);

        // Deadband to avoid jitter.
        if (Math.abs(rangeError) <= AIM_POSITION_TOLERANCE_IN) forward = 0;
        if (Math.abs(headingError) <= AIM_HEADING_TOLERANCE_DEG) turn = 0;

        // Intentionally no strafe: forward/backward + turn only.
        follower.manual(forward, 0, turn);
        aimStatus = "Facing " + aimTagLabel
                + String.format(" (range %.1f\", bearing %.1f deg)", aimTagRangeIn, aimTagBearingDeg);

        if (now - aimStartMs >= AIM_TIMEOUT_MS) {
            cancelAimMode("aim timeout");
        }
    }

    private void updateAimTargetFromVision() {
        GoalTagVision.GoalTarget best = findLaunchGoal();
        if (best == null) {
            // Keep last known tag measurement (best effort when interrupted).
            return;
        }

        double[] center = BioBuzzField.clusterCenterPedro(best.label);
        if (center == null) {
            return;
        }

        aimTarget = best;
        aimTagX = center[0];
        aimTagY = center[1];
        aimTagLabel = best.label;
        aimTagRangeIn = best.rangeIn;
        aimTagBearingDeg = best.bearingDeg;
        hasAimTag = true;
    }

    private Pose computeDesiredAimPose() {
        if (!hasAimTag) {
            return null;
        }

        if (aimPerpendicular) {
            // Perpendicular to hive face: use known cluster face normal + current localized pose.
            // (Needs correct vision localization/frame mapping.)
            double[] pose = BioBuzzField.clusterPerpendicularAimPosePedro(aimTagLabel, AIM_DISTANCE_IN);
            if (pose == null) {
                return null;
            }
            return POSES.of(pose[0], pose[1], pose[2]);
        }

        // Fallback pose estimate for face-tag mode (not used for manual control path).
        return computeAimPose(aimTagX, aimTagY, follower.pose());
    }

    private Pose computeAimPose(double tagX, double tagY, Pose current) {
        double dx = current.x() - tagX;
        double dy = current.y() - tagY;
        double dist = Math.hypot(dx, dy);
        if (dist < 1e-6) {
            double headingToTag = Math.atan2(tagY - current.y(), tagX - current.x());
            return POSES.of(current.x(), current.y(), Math.toDegrees(headingToTag));
        }
        double desiredX = tagX + (dx / dist) * AIM_DISTANCE_IN;
        double desiredY = tagY + (dy / dist) * AIM_DISTANCE_IN;
        double headingToTag = Math.atan2(tagY - desiredY, tagX - desiredX);
        return POSES.of(desiredX, desiredY, Math.toDegrees(headingToTag));
    }

    private void cancelAimMode(String reason) {
        aimMode = false;
        launchState = LaunchState.IDLE;
        aimTarget = null;
        hasAimTag = false;
        SPIN = false;
        aimStatus = "Canceled: " + reason;
        follower.stop();
    }

    /**
     * Called every loop while vision localization is active. Uses a fresh BioBuzz
     * AprilTag cluster pose (4-tag hive cluster) to correct Pedro/Pinpoint pose so
     * dead-wheel odometry drift is bounded by vision.
     */
    private boolean relocalizeFromVision() {
        if (vision == null || !vision.isAvailable()) {
            visionLocalizationStatus = vision == null ? "Vision not initialized" : "Camera unavailable: " + vision.getError();
            return false;
        }

        GoalTagVision.RobotFieldPose visionPose = vision.getRobotPose(LOCALIZATION_MAX_AGE_MS);
        lastVisionPose = visionPose;
        allianceUpSide = findAllianceUpSide();
        allianceUpSideStatus = describeAllianceUpSide();

        if (visionPose == null) {
            visionLocalizationStatus = "No fresh BioBuzz cluster pose";
            return false;
        }

        Pose corrected = POSES.of(
                visionPose.pedroX(), visionPose.pedroY(), visionPose.pedroHeadingDeg());
        Pose current = follower.pose();
        double positionError = current.distance(corrected);
        double headingError = Math.abs(normalizeDegrees(
                visionPose.pedroHeadingDeg() - Math.toDegrees(current.heading())));

        // Small disagreement is usually tag noise; snapping every frame causes jitter.
        if (positionError < RELOCALIZE_POSITION_THRESHOLD_IN
                && headingError < RELOCALIZE_HEADING_THRESHOLD_DEG) {
            hasVisionPose = true;
            visionLocalizationStatus = String.format("Skipped (%.1fin, %.1fdeg) %s",
                    positionError, headingError, visionPose.label);
            telemetry.addData("AprilTag relocalize", "skipped (%.1f in, %.1f deg)",
                    positionError, headingError);
            return false;
        }

        follower.setPose(corrected);
        hasVisionPose = true;
        visionLocalizationStatus = String.format("Applied (%.1fin, %.1fdeg) %s",
                positionError, headingError, visionPose.label);
        telemetry.addData("AprilTag relocalize", "%.1f, %.1f, %.0f (%s)",
                corrected.x(), corrected.y(), visionPose.pedroHeadingDeg(), visionPose.label);
        return true;
    }

    /** Refreshes visible-cluster state for telemetry/logic when not applying pose correction. */
    private void refreshVisionState() {
        if (vision == null || !vision.isAvailable()) {
            return;
        }
        lastVisionPose = vision.getRobotPose(LOCALIZATION_MAX_AGE_MS);
        allianceUpSide = findAllianceUpSide();
        allianceUpSideStatus = describeAllianceUpSide();
    }

    private void handleAllianceSelection() {
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        if (left && !wasAllianceLeftPressed) {
            alliance = GoalTagVision.Alliance.RED;
        } else if (right && !wasAllianceRightPressed) {
            alliance = GoalTagVision.Alliance.BLUE;
        }
        wasAllianceLeftPressed = left;
        wasAllianceRightPressed = right;
    }

    /** Best visible scorable (up-facing) BioBuzz cluster for our selected alliance. */
    private GoalTagVision.GoalTarget findAllianceUpSide() {
        if (vision == null || !vision.isAvailable()) {
            return null;
        }

        GoalTagVision.GoalTarget best = null;
        for (GoalTagVision.GoalTarget target : vision.getGoalTargets(GOAL_TAG_MAX_AGE_MS)) {
            if (target.alliance != alliance || !target.isScorable()) {
                continue;
            }
            if (isBetterClusterTarget(target, best)) {
                best = target;
            }
        }
        return best;
    }

    private static boolean isBetterClusterTarget(GoalTagVision.GoalTarget candidate, GoalTagVision.GoalTarget currentBest) {
        if (currentBest == null) {
            return true;
        }
        if (candidate.percentVisible != currentBest.percentVisible) {
            return candidate.percentVisible > currentBest.percentVisible;
        }
        if (candidate.ageMs != currentBest.ageMs) {
            return candidate.ageMs < currentBest.ageMs;
        }
        return Math.abs(candidate.bearingDeg) < Math.abs(currentBest.bearingDeg);
    }

    private String describeAllianceUpSide() {
        if (vision == null || !vision.isAvailable()) {
            return "Camera unavailable";
        }
        if (allianceUpSide == null) {
            return "No UP cluster visible for " + alliance;
        }
        return allianceUpSide.label + " (" + allianceUpSide.percentVisible + "%, bearing "
                + String.format("%.1f", allianceUpSide.bearingDeg) + "deg)";
    }

    // (left stick now launches from the closest valid position; right stick runs
    // the legacy AprilTag aim mode when USE_APRILTAG is enabled)



    /**
     * Finds the up-facing BioBuzz hive cluster for our selected alliance.
     * BioBuzz clusters are 4-tag families (RED/BLUE, each hive has 2 sides = 2 clusters).
     * The "up" side is the scorable (upward-facing) cluster.
     */
    private GoalTagVision.GoalTarget findLaunchGoal() {
        if (vision == null || !vision.isAvailable()) {
            return null;
        }

        // Prefer our alliance's UP side. This is the scorable side of our alliance hive.
        GoalTagVision.GoalTarget allianceBest = findAllianceUpSide();
        if (allianceBest != null) {
            return allianceBest;
        }

        // Fallback: any visible scorable cluster (useful before alliance is set / in testing).
        GoalTagVision.GoalTarget best = null;
        for (GoalTagVision.GoalTarget target : vision.getGoalTargets(GOAL_TAG_MAX_AGE_MS)) {
            if (!target.isScorable()) {
                continue;
            }
            if (isBetterClusterTarget(target, best)) {
                best = target;
            }
        }
        return best;
    }

    private void beginShooting(GoalTagVision.GoalTarget target) {
        if (launchSequenceCommand != null && launchSequenceCommand.isScheduled()) {
            return;
        }

        launchState = LaunchState.SHOOTING;
        launchTarget = target;
        launchStatus = "Shooting at " + target.label + " (" + target.percentVisible + "%)";
        aimStatus = launchStatus;

        // Stop drive motors while shooting (avoid Pedro hold() RUN_TO_POSITION mode).
        follower.stop();

        // Keep intake, flywheel, and rubber running; gate/feed stay off while spinning up.
        intakeWheel.setPower(-1);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
        rubber.setPower(RUBBER_POWER);
        leftIntake.setPower(0);
        rightIntake.setPower(0);
        feedToFlyWheel.setPower(0);

        // Run the Ivy-based launch sequence (mirrors StudioAutoSlantShort's shoot()).
        launchSequenceCommand = shoot();
        schedule(launchSequenceCommand);
    }

    private Command shoot() {
        return Command.build()
                .setStart(() -> {
                    long now = System.currentTimeMillis();

                    ballLaunch = 0;
                    atSpeedCount = 0;
                    shootStartMs = now;
                    stepStartMs = now;
                    feedStartMs = 0;
                    peakVelocity = 0;
                    feeding = false;
                    shootAborted = false;

                    // Keep rubber running continuously through the whole launch sequence.
                    rubber.setPower(RUBBER_POWER);
                    FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
                })
                .setExecute(() -> {
                    long now = System.currentTimeMillis();

                    // Hold-to-launch: releasing the trigger stops the sequence.
                    if (shootRequiresTriggerHeld && !shootTriggerHeld) {
                        shootAborted = true;
                        launchStatus = "Launch: canceled (trigger released)";
                        return;
                    }

                    if (now - shootStartMs >= SHOOT_TIMEOUT_MS) {
                        abortProgram();
                        return;
                    }

                    if (now - stepStartMs >= STEP_TIMEOUT_MS) {
                        abortProgram();
                        return;
                    }

                    double velocity = FlyWheel.getVelocity();

                    telemetry.addData("Balls launched", ballLaunch);
                    telemetry.addData("Feeding", feeding);

                    if (!feeding) {
                        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
                        rubber.setPower(RUBBER_POWER);

                        boolean inRange =
                                velocity >= FLYWHEEL_VELOCITY - SHOOT_VELOCITY_TOLERANCE
                                        && velocity <= FLYWHEEL_VELOCITY + SHOOT_VELOCITY_TOLERANCE;

                        // Ignore startup noise right after the motor is commanded.
                        boolean minSpinupElapsed = (now - stepStartMs) >= MIN_SPINUP_MS;

                        // Require several consecutive good samples, not just one.
                        if (inRange && minSpinupElapsed) {
                            atSpeedCount++;
                        } else {
                            atSpeedCount = 0;
                        }

                        telemetry.addData("Flywheel Velocity", velocity);
                        telemetry.addData("At-speed loops", atSpeedCount);

                        if (atSpeedCount >= AT_SPEED_LOOPS) {
                            // Step 2 starts now.
                            feeding = true;
                            feedStartMs = now;
                            stepStartMs = now;
                            peakVelocity = velocity;
                            atSpeedCount = 0;

                            feedToFlyWheel.setPower(SHOOT_FEED_POWER);
                            rubber.setPower(RUBBER_POWER);
                            launchStatus = "Feeding ball " + (ballLaunch + 1);
                        }
                        return;
                    }

                    if (velocity > peakVelocity) {
                        peakVelocity = velocity;
                    }

                    boolean ballLeft =
                            (peakVelocity - velocity) >= FLYWHEEL_DROP_THRESHOLD;

                    // Soft fallback: skip this ball and start the next loop.
                    boolean ballTimedOut =
                            (now - feedStartMs) >= BALL_FEED_TIMEOUT_MS;

                    if (ballLeft || ballTimedOut) {
                        ballLaunch++;
                        feeding = false;
                        stopFeedGate();
                        rubber.setPower(RUBBER_POWER);

                        // Next execute() starts step 1 again.
                        stepStartMs = now;
                        atSpeedCount = 0;
                        launchStatus = "Launched " + ballLaunch + " / " + BALLS_TO_SHOOT;
                    }
                })
                .setDone(() -> ballLaunch >= BALLS_TO_SHOOT || shootAborted)
                .setEnd(endCondition -> {
                    stopFeedGate();
                    rubber.setPower(RUBBER_POWER);
                    feedToFlyWheel.setPower(0.5);
                    shootRequiresTriggerHeld = false;
                    launchSequenceCommand = null;
                    launchState = LaunchState.IDLE;
                    if (!shootAborted) {
                        launchStatus = "Launch: complete (" + ballLaunch + "/" + BALLS_TO_SHOOT + ")";
                    }
                });
    }

    private void abortProgram() {
        shootAborted = true;
        stopMechanisms();
        requestOpModeStop();
    }

    private void stopFeedGate() {
        feedToFlyWheel.setPower(0);
    }

    private void stopMechanisms() {
        intakeWheel.setPower(-1);
        rubber.setPower(RUBBER_POWER);
        leftIntake.setPower(0);
        rightIntake.setPower(0);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
        feedToFlyWheel.setPower(0.5);
    }

    /** Stops the scheduled Ivy launch-sequence command, if it is still running. */
    private void cancelLaunchSequenceCommand() {
        if (launchSequenceCommand != null && launchSequenceCommand.isScheduled()) {
            launchSequenceCommand.cancel();
        }
        launchSequenceCommand = null;
    }

    private void stopOrientMode(String reason) {
        launchMode = false;
        aimMode = false;
        if (launchState != LaunchState.SHOOTING) {
            launchState = LaunchState.IDLE;
        }
        launchTarget = null;
        activeLaunchPosition = null;
        dedicatedLaunchPosition = null;
        hasAimTag = false;
        launchStatus = reason;
        aimStatus = reason;
        follower.stop();
    }

    private void cancelLaunchMode(String reason) {
        stopOrientMode("Canceled: " + reason);
    }

    private void finishLaunchMode(String reason) {
        stopOrientMode("Finished: " + reason);
    }

    private static double normalizeDegrees(double degrees) {
        double wrapped = degrees % 360.0;
        if (wrapped < -180.0) {
            wrapped += 360.0;
        } else if (wrapped > 180.0) {
            wrapped -= 360.0;
        }
        return wrapped;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private void reportTelemetry() {
        telemetry.addData("OpMode", getClass().getSimpleName());
        telemetry.addData("Alliance", alliance + " (init: dpad left=RED, right=BLUE)");
        telemetry.addData("LOCK", LOCK);
        telemetry.addData("Target Velocity", targetFlyWheelVelocity);
        telemetry.addData("Actual Velocity", FlyWheel.getVelocity());
        telemetry.addData("FlyWheel SPIN (A toggle)", SPIN);
        telemetry.addData("Aim mode", aimMode ? (launchState == LaunchState.SHOOTING ? "SHOOTING" : aimStatus) : aimStatus);
        telemetry.addData("Launch mode", launchMode ? launchState : "off");
        telemetry.addData("Launch status", launchStatus);
        telemetry.addData("Flower intake position", flowerIntake.getPosition());
        if (launchMode && launchState == LaunchState.NAVIGATING && activeLaunchPosition != null) {
            telemetry.addData("Driving to position", activeLaunchPosition.name);
        }

        Pose pose = follower.pose();
        telemetry.addData("Pedro pose", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));

        if (activeLaunchPosition != null) {
            telemetry.addData("Launch position", "%s (%.1f, %.1f, %.1f)",
                    activeLaunchPosition.name,
                    activeLaunchPosition.pose.x(),
                    activeLaunchPosition.pose.y(),
                    Math.toDegrees(activeLaunchPosition.pose.heading()));
            double distanceToLaunchPos = Math.hypot(
                    pose.x() - activeLaunchPosition.pose.x(),
                    pose.y() - activeLaunchPosition.pose.y());
            double headingErrorToLaunchPos = Math.abs(normalizeDegrees(
                    Math.toDegrees(pose.heading() - activeLaunchPosition.pose.heading())));
            telemetry.addData("Distance to launch pos", "%.2f in", distanceToLaunchPos);
            telemetry.addData("Heading err to launch pos", "%.2f deg", headingErrorToLaunchPos);
            boolean posStartOk = distanceToLaunchPos <= LAUNCH_START_POSITION_TOLERANCE_IN;
            boolean headingStartOk = headingErrorToLaunchPos <= LAUNCH_START_HEADING_TOLERANCE_DEG;
            telemetry.addData("Within launch start", "%s (pos=%s hdg=%s, pos<=%.1f, hdg<=%.1f)",
                    posStartOk && headingStartOk,
                    posStartOk,
                    headingStartOk,
                    LAUNCH_START_POSITION_TOLERANCE_IN,
                    LAUNCH_START_HEADING_TOLERANCE_DEG);
        }

        if (launchMode) {
            telemetry.addData("Balls launched", ballLaunch);
            telemetry.addData("Feeding", feeding);
            telemetry.addData("At-speed loops", atSpeedCount);
        }

        if (vision != null && vision.isAvailable()) {
            telemetry.addData("Vision localization", USE_VISION_LOCALIZATION ? "ON" : "OFF");
            telemetry.addData("Vision relocalize", visionLocalizationStatus);
            telemetry.addData("Has vision pose", hasVisionPose);
            telemetry.addData("Alliance hive side UP", allianceUpSideStatus);

            GoalTagVision.RobotFieldPose visionPose = lastVisionPose != null
                    ? lastVisionPose
                    : vision.getRobotPose(GOAL_TAG_MAX_AGE_MS);
            if (visionPose != null) {
                telemetry.addData("Vision pose", "%.1f, %.1f, %.1f (%s, %d%%, tilt %.1f)",
                        visionPose.pedroX(), visionPose.pedroY(),
                        visionPose.pedroHeadingDeg(), visionPose.label,
                        visionPose.percentVisible, visionPose.hiveTiltDeg);
                telemetry.addData("Vision level err", "%.1f deg", visionPose.levelErrorDeg);
            } else {
                telemetry.addData("Vision pose", "none valid");
            }

            // Show all visible BioBuzz clusters (4 clusters total on field, each 4 tags).
            java.util.List<GoalTagVision.GoalTarget> visibleClusters = vision.getGoalTargets(GOAL_TAG_MAX_AGE_MS);
            telemetry.addData("Visible BioBuzz clusters", visibleClusters.size());
            for (GoalTagVision.GoalTarget cluster : visibleClusters) {
                telemetry.addData("Cluster", "%s (%s) %s %d%% range %.1f bearing %.1f",
                        cluster.label,
                        cluster.alliance,
                        cluster.isScorable() ? "UP/SCORABLE" : "DOWN",
                        cluster.percentVisible,
                        cluster.rangeIn,
                        cluster.bearingDeg);
            }

            if (USE_APRILTAG_AIM) {
                Pose desired = computeDesiredAimPose();
                if (desired != null) {
                    telemetry.addData("Aim target", "%.1f, %.1f, %.0f (%s, %s)",
                            desired.x(), desired.y(), Math.toDegrees(desired.heading()),
                            aimTagLabel, aimPerpendicular ? "perp" : "face-tag");
                }
            }

            GoalTagVision.GoalTarget target = findLaunchGoal();
            telemetry.addData("Launch goal", target != null
                    ? target.label + " (" + (target.isScorable() ? "UP" : "DOWN") + ")"
                    : "not up/in view");
        } else if (vision != null) {
            telemetry.addData("Vision", "camera unavailable: " + vision.getError());
        } else {
            telemetry.addData("Vision", "disabled");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        if (launchSequenceCommand != null && launchSequenceCommand.isScheduled()) {
            launchSequenceCommand.cancel();
        }
        if (launchMode) {
            cancelLaunchMode("OpMode stopped");
        }
        stopMechanisms();
        if (vision != null) {
            vision.close();
        }
    }
}
