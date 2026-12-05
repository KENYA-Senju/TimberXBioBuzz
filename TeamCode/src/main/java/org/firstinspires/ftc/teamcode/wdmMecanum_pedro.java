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

    // ---- Autonomous launch navigation (same pose as wdmSlantFar) ----
    private static final PoseFactory POSES = PoseFactory.degrees();
    private static final Pose LAUNCH_POSE = POSES.of(25.5, 9, 35);

    // The fixed launch pose was tuned for the RED audience CELL being up.
    private static final String LAUNCH_GOAL_LABEL = BioBuzzField.RED_AUDIENCE;
    private static final double LAUNCH_MAX_BEARING_DEG = 20.0;

    // A start pose is only trusted if the tag frame is this fresh.
    private static final long LOCALIZATION_MAX_AGE_MS = 500;
    private static final double ARRIVAL_POSITION_TOLERANCE_IN = 1.0;
    private static final double ARRIVAL_HEADING_TOLERANCE_DEG = 2.0;
    private static final long ARRIVAL_SETTLE_MS = 150;
    private static final long NAVIGATION_TIMEOUT_MS = 25000;
    private static final long GOAL_VERIFY_TIMEOUT_MS = 3000;

    // If the robot starts facing away from the HIVE, slowly rotate in place
    // until a tag pose is acquired.  The driver is holding the run button, so
    // this is intentional.
    private static final double SEARCH_TURN = 0.3;
    private static final long SEARCH_TIMEOUT_MS = 12000;

    // ---- Shooter / launch sequence tuning (kept in sync with wdmSlantFar) ----
    private static final double FLYWHEEL_VELOCITY = 1100.0;
    private static final int BALLS_TO_SHOOT = 4;
    private static final double SHOOT_VELOCITY_TOLERANCE = 10.0;
    private static final double SHOOT_FEED_POWER = -0.5;
    private static final double RUBBER_POWER = -0.5;
    private static final double FLYWHEEL_DROP_THRESHOLD = 100.0;
    private static final long MIN_SPINUP_MS = 250;
    private static final int AT_SPEED_LOOPS = 5;
    private static final long STEP_TIMEOUT_MS = 5000;
    private static final long BALL_FEED_TIMEOUT_MS = 3000;
    private static final long SHOOT_TIMEOUT_MS = 20000;

    // Aim verification only trusts a goal tag this fresh.
    private static final long GOAL_TAG_MAX_AGE_MS = 500;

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
        SEARCHING,
        NAVIGATING,
        VERIFYING_GOAL,
        SHOOTING
    }

    private boolean launchMode = false;
    private LaunchState launchState = LaunchState.IDLE;
    private boolean wasLaunchButtonPressed = false;
    private GoalTagVision.GoalTarget launchTarget;
    private String launchStatus = "Idle";
    private long searchStartMs;
    private long navigationStartMs;
    private long arrivalStartMs;
    private long settledSinceMs;
    private long shootStartMs;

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
            if (launchState == LaunchState.SEARCHING) {
                updateSearch();
            } else if (launchState == LaunchState.NAVIGATING) {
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

        // TeleOp can start anywhere, so the first job is an absolute pose from
        // whatever HIVE cluster the camera can see.
        GoalTagVision.RobotFieldPose startPose = vision.getRobotPose(LOCALIZATION_MAX_AGE_MS);
        if (startPose == null) {
            beginSearch();
            return;
        }

        beginNavigation(startPose);
    }

    /**
     * Slowly turns on the spot until a HIVE cluster is in view.  Without this a
     * robot that happens to start facing away could never acquire a field pose.
     */
    private void beginSearch() {
        launchMode = true;
        launchState = LaunchState.SEARCHING;
        launchTarget = null;
        searchStartMs = System.currentTimeMillis();
        launchStatus = "Searching for AprilTag...";

        stopMechanisms();
        follower.stop();
        follower.manual(0, 0, SEARCH_TURN);
    }

    private void updateSearch() {
        long now = System.currentTimeMillis();

        GoalTagVision.RobotFieldPose startPose = vision.getRobotPose(LOCALIZATION_MAX_AGE_MS);
        if (startPose != null) {
            beginNavigation(startPose);
            return;
        }

        follower.manual(0, 0, SEARCH_TURN);

        if (now - searchStartMs >= SEARCH_TIMEOUT_MS) {
            cancelLaunchMode("no AprilTag found while searching");
        }
    }

    private void beginNavigation(GoalTagVision.RobotFieldPose startPose) {
        long now = System.currentTimeMillis();

        launchMode = true;
        launchState = LaunchState.NAVIGATING;
        launchTarget = null;
        navigationStartMs = now;
        arrivalStartMs = 0;
        settledSinceMs = -1;
        launchStatus = "Navigating to launch pose";

        stopMechanisms();

        Pose start = POSES.of(
                startPose.pedroX(), startPose.pedroY(), startPose.pedroHeadingDeg());

        follower.stop();
        follower.setPose(start);
        follower.follow(Paths.line(start, LAUNCH_POSE).linear(start, LAUNCH_POSE));

        telemetry.addData("AprilTag start", "%.1f, %.1f, %.0f (%s, %d%%)",
                start.x(), start.y(), startPose.pedroHeadingDeg(),
                startPose.label, startPose.percentVisible);
    }

    private void updateNavigation() {
        long now = System.currentTimeMillis();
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
                // Freeze exactly where the shot was tuned to happen.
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

        if (now - arrivalStartMs >= GOAL_VERIFY_TIMEOUT_MS) {
            cancelLaunchMode("no up-facing " + LAUNCH_GOAL_LABEL + " goal");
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
            if (Math.abs(target.bearingDeg) > LAUNCH_MAX_BEARING_DEG) {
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

        // Keep defending the verified pose for the whole shot.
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

        if (vision != null && vision.isAvailable()) {
            GoalTagVision.RobotFieldPose visionPose =
                    vision.getRobotPose(LOCALIZATION_MAX_AGE_MS);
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
