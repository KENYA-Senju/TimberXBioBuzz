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
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.pedro.Constants_New;

@TeleOp(name = "Studio Teleop", group = "Competition-ready")
public class StudioTeleop extends OpMode {
    private static final String CAMERA_NAME = "webcam 1";

    // ---- Launch controls (hold) ----
    // Left stick: navigate to the closest valid launch position, then shoot.
    // Left bumper + A/B/X/Y or d-pad: navigate to that exact valid position, then shoot.
    // Right stick: legacy AprilTag aim mode, only active when USE_APRILTAG is true.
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

    // ---- Shooter / launch sequence tuning (kept in sync with wdmSlantFar) ----
    private static final double FLYWHEEL_VELOCITY = 1020.0;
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
    //Optimal Shooting Positions
    private final Pose slant_start = POSES.of(25.13,11.41,54.1);
    private final Pose  far_pos_left = POSES.of(16.5, 20.3, 44.45);
    private final Pose med_pos_left = POSES.of(26.25, 19.7, 51.94);
    private final Pose close_pos_left = POSES.of(30.0969, 11.4217, 60);
    //Same Code Inverted
    private final Pose  far_pos_right = POSES.of(97.5, 20.3, 135.55);
    private final Pose med_pos_right = POSES.of(87.75, 19.7, 128.06 );
    private final Pose close_pos_right = POSES.of(82.9031, 12.7, 120.7);

    // ---- Valid launch positions ----
    // The left-stick launchMode navigates to whichever of these is closest to the
    // robot.  Dedicated controls always navigate to their exact position.
    private static final double LAUNCH_POSITION_TOLERANCE_IN = 2.0;
    private static final double LAUNCH_HEADING_TOLERANCE_DEG = 4.0;

    // AprilTag aiming is intentionally disabled until the vision pipeline is
    // tuned.  Flip this to true to put the old camera-based aim mode back into
    // the control flow; launchMode itself never uses the camera.
    private static final boolean USE_APRILTAG = false;

    private static final ValidLaunchPosition[] VALID_LAUNCH_POSITIONS = {
            new ValidLaunchPosition("left1", POSES.of(16.9, 20.0, 44.6)),
            new ValidLaunchPosition("left2", POSES.of(24.6, 11.71, 53.82)),
            new ValidLaunchPosition("left3", POSES.of(20.1, 23.7, 39.7)),
            new ValidLaunchPosition("right1", POSES.of(99.5, 16.16, 131.88)),
            new ValidLaunchPosition("right2", POSES.of(87.9, 11.98, 120.03)),
            new ValidLaunchPosition("right3", POSES.of(103.59, 22.57, 136.89)),
            new ValidLaunchPosition("invRight1", POSES.of(36.54, 123.26, 308.84)),
            new ValidLaunchPosition("invRight2", POSES.of(50.4, 131.47, 299.37)),
            new ValidLaunchPosition("invLeft1", POSES.of(109.32, 114.06, 212.04)),
            new ValidLaunchPosition("invLeft2", POSES.of(101.67, 116.41, 215.38)),
            new ValidLaunchPosition("invLeft3", POSES.of(109.36, 105.89, 207.51)),
            new ValidLaunchPosition("invRight3", POSES.of(62.87, 123.57, 286.23)),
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

    private double targetFlyWheelVelocity = FLYWHEEL_VELOCITY;
    private double LOCK = 0.5;

    private boolean SPIN = false;
    private boolean wasAPressed = false;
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
    private ValidLaunchPosition activeLaunchPosition;
    private ValidLaunchPosition dedicatedLaunchPosition;
    // Prevents a completed launch from immediately restarting while the button
    // is still held.  Cleared when every launch trigger is released.
    private boolean suppressLaunchUntilRelease = false;
    private long navigationStartMs;
    private long arrivalStartMs;
    private long settledSinceMs;
    private long shootStartMs;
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

        //CHANGE THIS AFTER TESTING
       /* follower.setPose(OpModeStorage.autonomousEndPose);*/

        follower.setPose(PoseFactory.degrees().of(57,9,90));

        if (USE_APRILTAG) {
            vision = new GoalTagVision(hardwareMap, CAMERA_NAME);
        } else {
            vision = null;
        }

        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        rubber = hardwareMap.get(DcMotor.class, "rubber");
        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");

        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
        intakeWheel.setDirection(DcMotor.Direction.REVERSE);

        if (USE_APRILTAG) {
            launchStatus = vision.isAvailable() ? "Ready" : "Camera unavailable: " + vision.getError();
        } else {
            launchStatus = "Ready (AprilTag disabled)";
        }

        //Flywheel PIDF Coefficients Integration
        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        FlyWheel.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        FlyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FlyWheel.setDirection(DcMotorSimple.Direction.FORWARD);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P,0,0,F);
        FlyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
    }

    @Override
    public void loop() {
        handleLaunchButton();

        if (launchMode) {
            updateLaunchMode();
        } else {
            handleAimButton();

            if (aimMode) {
                // Only perpendicular mode uses absolute field localization.
                // Face-tag mode is purely camera range/bearing based (no field-pose correction).
                poseCorrectedThisLoop = aimPerpendicular && relocalizeFromVision();
                updateAimMode();
            } else {
                runManualControl();
            }
        }

        follower.update();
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

        // Toggle only on the rising edge: gamepad1.a stays true for the whole
        // press, and loop() runs many times per press, so toggling on the level
        // would flip the command every loop and end up back at velocity 0.
//        boolean isAPressed = gamepad1.a;
//        if (isAPressed && !wasAPressed) {
//            SPIN = !SPIN;
//            FlyWheel.setVelocity(SPIN ? targetFlyWheelVelocity : 0);
//        }
//        wasAPressed = isAPressed;
        if(gamepad1.a) {
            FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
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

    /**
     * Left stick starts a launch at the closest valid position.  Left bumper
     * plus a face/d-pad button starts a launch at that exact position.  Both are
     * held controls: releasing them exits launch mode.
     */
    private void handleLaunchButton() {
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

        // A completed launch must not restart just because the button is still
        // down.  Wait for the driver to release everything first.
        if (suppressLaunchUntilRelease) {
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
            return findValidLaunchPosition("left2");
        }
        if (gamepad1.x) {
            return findValidLaunchPosition("right1");
        }
        if (gamepad1.y) {
            return findValidLaunchPosition("right2");
        }
        if (gamepad1.dpad_left) {
            return findValidLaunchPosition("invRight1");
        }
        if (gamepad1.dpad_up) {
            return findValidLaunchPosition("invRight2");
        }
        if (gamepad1.dpad_right) {
            return findValidLaunchPosition("invLeft1");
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
                : "Launch: navigating to " + activeLaunchPosition.name;
        navigationStartMs = now;
        launchTarget = null;

        stopMechanisms();
        follower.stop();
    }

    private void updateLaunchMode() {
        if (launchState == LaunchState.SHOOTING) {
            updateLaunchSequence();
            return;
        }

        Pose current = follower.pose();

        if (activeLaunchPosition == null) {
            activeLaunchPosition = findClosestValidPosition(current);
        }
        if (activeLaunchPosition == null) {
            cancelLaunchMode("no valid positions");
            return;
        }

        if (isWithinLaunchTolerance(current, activeLaunchPosition)) {
            follower.stop();
            beginLaunchSequence(activeLaunchPosition);
            return;
        }

        // Only start a new path when the previous one is finished.  Calling
        // follow() every loop would constantly reset the path.
        if (!follower.following()) {
            follower.follow(Paths.line(current, activeLaunchPosition.pose)
                    .linear(current, activeLaunchPosition.pose));
        }

        double distance = Math.hypot(
                current.x() - activeLaunchPosition.pose.x(),
                current.y() - activeLaunchPosition.pose.y());
        launchStatus = String.format("Launch: %s (%.1f in away)",
                activeLaunchPosition.name, distance);
    }

    private static boolean isWithinLaunchTolerance(Pose current, ValidLaunchPosition target) {
        double positionError = Math.hypot(
                current.x() - target.pose.x(),
                current.y() - target.pose.y());
        double headingError = Math.abs(normalizeDegrees(
                Math.toDegrees(current.heading() - target.pose.heading())));
        return positionError <= LAUNCH_POSITION_TOLERANCE_IN
                && headingError <= LAUNCH_HEADING_TOLERANCE_DEG;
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
        if (!USE_APRILTAG) {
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

        stopMechanisms();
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

        if (launchState == LaunchState.SHOOTING) {
            updateLaunchSequence();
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
        stopMechanisms();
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

    // (left stick now launches from the closest valid position; right stick runs
    // the legacy AprilTag aim mode when USE_APRILTAG is enabled)

    /**
     * Starts the existing launch sequence with no AprilTag/vision gating.  The
     * robot holds the valid position it was given while shooting.
     */
    private void beginLaunchSequence(ValidLaunchPosition position) {
        long now = System.currentTimeMillis();

        launchState = LaunchState.SHOOTING;
        launchTarget = null;
        shootStartMs = now;
        stepStartMs = now;
        feedStartMs = 0;
        ballLaunch = 0;
        atSpeedCount = 0;
        peakVelocity = 0;
        feeding = false;
        launchStatus = "Launching at " + position.name;

        follower.stop();
        follower.hold(position.pose);

        // Match the old sequence: intakes off, feed gate closed, and rubber off
        // while the flywheel spins up.
        intakeWheel.setPower(0);
        leftIntake.setPower(0);
        rightIntake.setPower(0);
        rubber.setPower(0);
        feedToFlyWheel.setPower(0);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
    }

    /**
     * Finds an up-facing RED or BLUE alliance goal tag. Any scorable goal is accepted
     * (pose/telemetry are updated from all visible tags; this gates the shoot).
     */
    private GoalTagVision.GoalTarget findLaunchGoal() {
        if (vision == null || !vision.isAvailable()) {
            return null;
        }

        GoalTagVision.GoalTarget best = null;
        for (GoalTagVision.GoalTarget target : vision.getGoalTargets(GOAL_TAG_MAX_AGE_MS)) {
            if (!target.isScorable()) {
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
        aimStatus = launchStatus;

        // Hold the computed aim pose while shooting.
        Pose desired = computeDesiredAimPose();
        Pose holdPose = desired != null ? desired : follower.pose();
        follower.stop();
        follower.hold(holdPose);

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
        aimMode = false;
        launchState = LaunchState.IDLE;
        launchTarget = null;
        activeLaunchPosition = null;
        dedicatedLaunchPosition = null;
        suppressLaunchUntilRelease = true;
        hasAimTag = false;
        SPIN = false;
        launchStatus = "Canceled: " + reason;
        aimStatus = launchStatus;
        follower.stop();
        stopMechanisms();
    }

    private void finishLaunchMode(String reason) {
        launchMode = false;
        aimMode = false;
        launchState = LaunchState.IDLE;
        launchTarget = null;
        activeLaunchPosition = null;
        dedicatedLaunchPosition = null;
        suppressLaunchUntilRelease = true;
        hasAimTag = false;
        SPIN = false;
        launchStatus = "Finished: " + reason;
        aimStatus = launchStatus;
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

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private void reportTelemetry() {
        telemetry.addData("OpMode", getClass().getSimpleName());
        telemetry.addData("LOCK", LOCK);
        telemetry.addData("Target Velocity", targetFlyWheelVelocity);
        telemetry.addData("Actual Velocity", FlyWheel.getVelocity());
        telemetry.addData("FlyWheel SPIN (A toggle)", SPIN);
        telemetry.addData("Aim mode", aimMode ? (launchState == LaunchState.SHOOTING ? "SHOOTING" : aimStatus) : aimStatus);
        telemetry.addData("Launch mode", launchMode ? launchState : "off");
        telemetry.addData("Launch status", launchStatus);

        Pose pose = follower.pose();
        telemetry.addData("Pedro pose", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));

        if (activeLaunchPosition != null) {
            telemetry.addData("Launch position", "%s (%.1f, %.1f, %.1f)",
                    activeLaunchPosition.name,
                    activeLaunchPosition.pose.x(),
                    activeLaunchPosition.pose.y(),
                    Math.toDegrees(activeLaunchPosition.pose.heading()));
            telemetry.addData("Distance to launch pos", "%.1f in", Math.hypot(
                    pose.x() - activeLaunchPosition.pose.x(),
                    pose.y() - activeLaunchPosition.pose.y()));
        }

        if (launchMode) {
            telemetry.addData("Balls launched", ballLaunch);
            telemetry.addData("Feeding", feeding);
            telemetry.addData("At-speed loops", atSpeedCount);
        }

        if (USE_APRILTAG && vision != null && vision.isAvailable()) {
            Pose desired = computeDesiredAimPose();
            if (desired != null) {
                telemetry.addData("Aim target", "%.1f, %.1f, %.0f (%s, %s)",
                        desired.x(), desired.y(), Math.toDegrees(desired.heading()),
                        aimTagLabel, aimPerpendicular ? "perp" : "face-tag");
            }
            telemetry.addData("Has vision pose", hasVisionPose);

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

            GoalTagVision.GoalTarget target = vision.getBestGoalTarget(GOAL_TAG_MAX_AGE_MS);
            if (target != null) {
                telemetry.addData("Goal tag", target.label
                        + " (" + target.alliance + ", " + target.percentVisible + "%)");
                telemetry.addData("Goal range (in)", "%.1f", target.rangeIn);
                telemetry.addData("Goal bearing (deg)", "%.1f", target.bearingDeg);
            } else {
                telemetry.addData("Goal tag", "none scorable in view");
            }

            telemetry.addData("Launch goal", findLaunchGoal() != null
                    ? "READY" : "not up/in view");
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
