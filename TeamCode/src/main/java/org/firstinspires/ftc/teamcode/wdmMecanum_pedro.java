package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants_New;

@TeleOp(name = "Pedro Mecanum", group = "WDM")
public class wdmMecanum_pedro extends OpMode {
    private static final String CAMERA_NAME = "webcam 1";

    // ---- Launch navigation (hold left stick) ----
    // AprilTag gives absolute field pose; Pinpoint/Pedro odometry tracks between tags.
    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final Pose LAUNCH_POSE = POSES.of(25.5, 9, 35);

    private static final String LAUNCH_GOAL_LABEL = BioBuzzField.RED_AUDIENCE;
    private static final long GOAL_TAG_MAX_AGE_MS = 500;

    // Re-localize from a fresh tag whenever one is visible.
    private static final long LOCALIZATION_MAX_AGE_MS = 500;
    // Ignore tiny tag/odometry disagreement to reduce jitter.
    private static final double RELOCALIZE_POSITION_THRESHOLD_IN = 2.0;
    private static final double RELOCALIZE_HEADING_THRESHOLD_DEG = 4.0;
    private static final double ARRIVAL_POSITION_TOLERANCE_IN = 1.5;
    private static final double ARRIVAL_HEADING_TOLERANCE_DEG = 3.0;
    private static final long ARRIVAL_SETTLE_MS = 150;
    private static final long NAVIGATION_TIMEOUT_MS = 25000;
    private static final long GOAL_VERIFY_TIMEOUT_MS = 3000;

    // ---- Shooter / launch sequence tuning (kept in sync with wdmSlantFar) ----
    private static final double FLYWHEEL_VELOCITY = 1100.0;
    private static final int BALLS_TO_SHOOT = 4;
    private static final double SHOOT_VELOCITY_TOLERANCE = 10.0;
    private static final double SHOOT_FEED_POWER = -0.5;
//    private static final double RUBBER_POWER = -0.5;
private static final double RUBBER_POWER = -1.0;
    private static final double FLYWHEEL_DROP_THRESHOLD = 100.0;
    private static final long MIN_SPINUP_MS = 250;
    private static final int AT_SPEED_LOOPS = 5;
    private static final long STEP_TIMEOUT_MS = 5000;
    private static final long BALL_FEED_TIMEOUT_MS = 3000;
    private static final long SHOOT_TIMEOUT_MS = 20000;


    private DcMotor feedToFlyWheel;
    private DcMotorEx FlyWheel;
    private DcMotor intakeWheel;
    private CRServo leftIntake;
    private CRServo rightIntake;
    private DcMotor rubber;
    private Follower follower;
    private GoalTagVision vision;

    private double targetFlyWheelVelocity = FLYWHEEL_VELOCITY;
    private double LOCK = 0.5;

    private boolean SPIN = false;
    private boolean wasRightBumperPressed = false;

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
    private GoalTagVision.GoalTarget launchTarget;
    private String launchStatus = "Idle";
    private long navigationStartMs;
    private long arrivalStartMs;
    private long settledSinceMs;
    private long shootStartMs;
    private boolean hasVisionPose = false;
    private boolean poseCorrectedThisLoop = false;

    // ---- shoot() runtime state (mirrors wdmSlantFar) ----
    private int ballLaunch;
    private int atSpeedCount;
    private long stepStartMs;
    private long feedStartMs;
    private double peakVelocity;
    private boolean feeding;

    /**
     * This function is executed when this Op Mode is selected from the Driver Station.
     */
    @Override
    public void init() {
        follower = Constants_New.create(hardwareMap);
        vision = new GoalTagVision(hardwareMap, CAMERA_NAME);

        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        rubber = hardwareMap.get(DcMotor.class, "rubber");
        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");
        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        FlyWheel.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        FlyWheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
        intakeWheel.setDirection(DcMotor.Direction.REVERSE);

        launchStatus = vision.isAvailable() ? "Ready" : "Camera unavailable: " + vision.getError();
    }

    @Override
    public void loop() {
        handleLaunchButton();

        if (launchMode) {
            // Continuously fuse AprilTag absolute pose into Pedro/Pinpoint odometry.
            poseCorrectedThisLoop = relocalizeFromVision();

            if (launchState == LaunchState.NAVIGATING) {
                updateNavigation();
            } else if (launchState == LaunchState.VERIFYING_GOAL) {
                updateGoalVerification();
            } else if (launchState == LaunchState.SHOOTING) {
                updateLaunchSequence();
            }
        } else {
            runManualControl();
        }

        follower.update();
        reportTelemetry();
    }

    private void runManualControl() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        follower.manual(forward, strafe, turn);
        handleFeedLock();

        // Control of intake and shooter - Copied from Author's OBJ
        if (gamepad1.right_trigger_pressed) {
            intakeWheel.setPower(1);
            leftIntake.setPower(1);
            rightIntake.setPower(-1);
            rubber.setPower(0.5);
        } else if (gamepad1.left_trigger_pressed) {
            intakeWheel.setPower(-1);
            leftIntake.setPower(1);
            rightIntake.setPower(-1);
            rubber.setPower(-0.5);
        } else {
            intakeWheel.setPower(0);
            leftIntake.setPower(0);
            rightIntake.setPower(0);
            rubber.setPower(0);
        }

        if (gamepad1.a) {
            if (SPIN) {
                FlyWheel.setVelocity(0);
                SPIN = false;
            } else {
                FlyWheel.setVelocity(targetFlyWheelVelocity);
                SPIN = true;
            }
        }
        if (gamepad1.x) {
            intakeWheel.setPower(-1);
        }
        if (gamepad1.y) {
            rubber.setPower(-0.1);
        }

        if (gamepad1.dpad_up) {
            feedToFlyWheel.setPower(-0.5);
        } else if (gamepad1.dpad_down) {
            feedToFlyWheel.setPower(0.5);
        } else {
            feedToFlyWheel.setPower(LOCK);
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

    private void handleLaunchButton() {
        boolean pressed = gamepad1.left_stick_button;

        if (!pressed) {
            wasLaunchButtonPressed = false;
            if (launchMode) {
                cancelLaunchMode("button released");
            }
            return;
        }

        if (launchMode || wasLaunchButtonPressed) {
            return;
        }

        wasLaunchButtonPressed = true;

        if (vision == null || !vision.isAvailable()) {
            launchStatus = "Camera unavailable";
            return;
        }

        beginNavigation();
    }

    /**
     * Called every loop while launch is active.  When an AprilTag pose is fresh,
     * it corrects Pedro/Pinpoint's pose so odometry drift is bounded by vision.
     */
    private boolean relocalizeFromVision() {
        GoalTagVision.RobotFieldPose visionPose = vision.getRobotPose(LOCALIZATION_MAX_AGE_MS);
        if (visionPose == null) {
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
            telemetry.addData("AprilTag relocalize", "skipped (%.1f in, %.1f deg)",
                    positionError, headingError);
            return false;
        }

        follower.setPose(corrected);
        hasVisionPose = true;
        telemetry.addData("AprilTag relocalize", "%.1f, %.1f, %.0f (%s)",
                corrected.x(), corrected.y(), visionPose.pedroHeadingDeg(), visionPose.label);
        return true;
    }

    private void beginNavigation() {
        long now = System.currentTimeMillis();

        launchMode = true;
        launchState = LaunchState.NAVIGATING;
        launchTarget = null;
        navigationStartMs = now;
        arrivalStartMs = 0;
        settledSinceMs = -1;
        hasVisionPose = false;
        launchStatus = "Navigating to launch pose";

        stopMechanisms();
        follower.stop();

        // Seed from vision now if available; otherwise keep current Pinpoint pose
        // and correct it as soon as a tag is seen.
        relocalizeFromVision();

        Pose start = follower.pose();
        follower.follow(Paths.line(start, LAUNCH_POSE).linear(start, LAUNCH_POSE));
    }

    private void updateNavigation() {
        long now = System.currentTimeMillis();

        // Re-anchor path only when vision actually corrected pose, to avoid jitter.
        if (poseCorrectedThisLoop) {
            Pose start = follower.pose();
            if (start.distance(LAUNCH_POSE) > ARRIVAL_POSITION_TOLERANCE_IN) {
                follower.follow(Paths.line(start, LAUNCH_POSE).linear(start, LAUNCH_POSE));
            }
        }

        Pose pose = follower.pose();
        double positionError = pose.distance(LAUNCH_POSE);
        double headingError = Math.abs(normalizeDegrees(
                Math.toDegrees(pose.heading() - LAUNCH_POSE.heading())));

        boolean atPose = positionError <= ARRIVAL_POSITION_TOLERANCE_IN
                && headingError <= ARRIVAL_HEADING_TOLERANCE_DEG;

        if (atPose) {
            if (settledSinceMs < 0) {
                settledSinceMs = now;
            } else if (now - settledSinceMs >= ARRIVAL_SETTLE_MS) {
                follower.stop();
                follower.hold(LAUNCH_POSE);
                arrivalStartMs = now;
                launchState = LaunchState.VERIFYING_GOAL;
                launchStatus = "At launch pose - verifying goal";
                return;
            }
        } else {
            settledSinceMs = -1;
        }

        if (now - navigationStartMs >= NAVIGATION_TIMEOUT_MS) {
            cancelLaunchMode("navigation timeout");
        }
    }

    private void updateGoalVerification() {
        long now = System.currentTimeMillis();

        GoalTagVision.GoalTarget target = findLaunchGoal();
        if (target != null) {
            beginShooting(target);
            return;
        }

        // If we never actually saw a tag, don't shoot blindly from odometry alone.
        if (!hasVisionPose) {
            launchStatus = "Waiting for AprilTag to confirm pose";
        }

        if (now - arrivalStartMs >= GOAL_VERIFY_TIMEOUT_MS) {
            cancelLaunchMode(hasVisionPose
                    ? "no up-facing " + LAUNCH_GOAL_LABEL + " goal"
                    : "no AprilTag pose seen");
        }
    }

    /**
     * The launch pose assumes the RED audience CELL is the one facing up, so
     * only that cluster is a valid target here.  If the other CELL is up the
     * goal is roughly 25 degrees to the left and shooting would miss.
     */
    private GoalTagVision.GoalTarget findLaunchGoal() {
        if (vision == null || !vision.isAvailable()) {
            return null;
        }

        GoalTagVision.GoalTarget best = null;
        for (GoalTagVision.GoalTarget target : vision.getGoalTargets(GOAL_TAG_MAX_AGE_MS)) {
            if (!target.isScorable() || !target.isRed()) {
                continue;
            }
            if (!LAUNCH_GOAL_LABEL.equals(target.label)) {
                continue;
            }
            if (best == null
                    || Math.abs(target.bearingDeg) < Math.abs(best.bearingDeg)) {
                best = target;
            }
        }
        return best;
    }

    private void beginShooting(GoalTagVision.GoalTarget target) {
        long now = System.currentTimeMillis();

        launchState = LaunchState.SHOOTING;
        launchTarget = target;
        shootStartMs = now;
        stepStartMs = now;
        feedStartMs = 0;
        ballLaunch = 0;
        atSpeedCount = 0;
        peakVelocity = 0;
        feeding = false;
        launchStatus = "Shooting at " + target.label + " (" + target.percentVisible + "%)";

        // Hold the launch pose while shooting.
        follower.stop();
        follower.hold(LAUNCH_POSE);

        // Match wdmSlantFar: intakes off, feed gate closed, rubber off while the
        // flywheel spins up.  Without this the manual LOCK power would keep
        // pushing a ball into the launcher before it is at speed.
        intakeWheel.setPower(0);
        leftIntake.setPower(0);
        rightIntake.setPower(0);
        rubber.setPower(0);
        feedToFlyWheel.setPower(0);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
    }

    private void updateLaunchSequence() {
        long now = System.currentTimeMillis();

        // Losing sight of the goal does not abort the launch: the HIVE can tip,
        // and the camera can be briefly blocked, while Pedro keeps holding the
        // pose that was verified when the button was pressed.

        // Overall timeout: stop launching and give control back to the driver.
        if (now - shootStartMs >= SHOOT_TIMEOUT_MS) {
            cancelLaunchMode("overall timeout");
            return;
        }

        // Any single step taking too long: stop launching.
        if (now - stepStartMs >= STEP_TIMEOUT_MS) {
            cancelLaunchMode("step timeout");
            return;
        }

        double velocity = FlyWheel.getVelocity();

        // Step 1: spin up / spin back up.
        if (!feeding) {
            FlyWheel.setVelocity(FLYWHEEL_VELOCITY);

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

        // Step 2: watch for the sudden velocity drop.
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
            stopShootingMotors();

            // Next execute() starts step 1 again.
            stepStartMs = now;
            atSpeedCount = 0;
            launchStatus = "Launched " + ballLaunch + " / " + BALLS_TO_SHOOT;

            if (ballLaunch >= BALLS_TO_SHOOT) {
                finishLaunchMode("complete");
            }
        }
    }

    private void stopShootingMotors() {
        feedToFlyWheel.setPower(0);
        rubber.setPower(0);
    }

    private void stopMechanisms() {
        intakeWheel.setPower(0);
        rubber.setPower(0);
        leftIntake.setPower(0);
        rightIntake.setPower(0);
        FlyWheel.setVelocity(0);
        feedToFlyWheel.setPower(0);
    }

    private void cancelLaunchMode(String reason) {
        launchMode = false;
        launchState = LaunchState.IDLE;
        launchTarget = null;
        SPIN = false;
        launchStatus = "Canceled: " + reason;
        follower.stop();
        stopMechanisms();
    }

    private void finishLaunchMode(String reason) {
        launchMode = false;
        launchState = LaunchState.IDLE;
        launchTarget = null;
        SPIN = false;
        launchStatus = "Finished: " + reason;
        follower.stop();
        stopMechanisms();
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

    private void reportTelemetry() {
        telemetry.addData("OpMode", getClass().getSimpleName());
        telemetry.addData("LOCK", LOCK);
        telemetry.addData("Target Velocity", targetFlyWheelVelocity);
        telemetry.addData("Actual Velocity", FlyWheel.getVelocity());
        telemetry.addData("Launch mode", launchMode ? launchState.toString() : launchStatus);

        Pose pose = follower.pose();
        telemetry.addData("Pedro pose", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Launch target", "%.1f, %.1f, %.0f",
                LAUNCH_POSE.x(), LAUNCH_POSE.y(), Math.toDegrees(LAUNCH_POSE.heading()));
        telemetry.addData("Has vision pose", hasVisionPose);

        if (vision != null && vision.isAvailable()) {
            GoalTagVision.RobotFieldPose visionPose =
                    vision.getRobotPose(GOAL_TAG_MAX_AGE_MS);
            if (visionPose != null) {
                telemetry.addData("Vision pose", "%.1f, %.1f, %.1f (%s, %d%%, tilt %.0f)",
                        visionPose.pedroX(), visionPose.pedroY(),
                        visionPose.pedroHeadingDeg(), visionPose.label,
                        visionPose.percentVisible, visionPose.hiveTiltDeg);
                telemetry.addData("Vision level err", "%.1f deg", visionPose.levelErrorDeg);
            } else {
                telemetry.addData("Vision pose", "none valid");
            }
        }

        GoalTagVision.GoalTarget target = vision == null
                ? null
                : vision.getBestGoalTarget(GOAL_TAG_MAX_AGE_MS);

        if (target != null) {
            telemetry.addData("Goal tag", target.label
                    + " (" + target.alliance + ", " + target.percentVisible + "%)");
            telemetry.addData("Goal roll (deg)", "%.1f", target.rollDeg);
            telemetry.addData("Goal range (in)", "%.1f", target.rangeIn);
            telemetry.addData("Goal bearing (deg)", "%.1f", target.bearingDeg);
            telemetry.addData("Goal age (ms)", target.ageMs);
        } else if (launchMode && launchTarget != null) {
            telemetry.addData("Goal tag", "LOST - holding " + launchTarget.label);
        } else if (vision != null && !vision.isAvailable()) {
            telemetry.addData("Goal tag", "camera unavailable");
        } else {
            telemetry.addData("Goal tag", "none scorable in view");
            // Show why a cluster was rejected (usually because its CELL is down).
            if (vision != null) {
                for (GoalTagVision.GoalTarget seen : vision.getGoalTargets(GOAL_TAG_MAX_AGE_MS)) {
                    telemetry.addData("Seen",
                            seen.label + " roll " + String.format("%.1f", seen.rollDeg)
                                    + (seen.isScorable() ? " UP" : " down"));
                }
            }
        }

        telemetry.addData("Launch goal", findLaunchGoal() != null
                ? "READY" : "not up/in view");

        if (launchMode) {
            telemetry.addData("Balls launched", ballLaunch);
            telemetry.addData("Feeding", feeding);
            telemetry.addData("At-speed loops", atSpeedCount);
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        if (launchMode) {
            cancelLaunchMode("OpMode stopped");
        }
        if (vision != null) {
            vision.close();
        }
    }
}
