package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;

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
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants_New;

@TeleOp(name = "Studio Teleop", group = "Competition-ready")
public class StudioTeleop extends OpMode {

    // ---- Launch controls (hold) ----
    // Left stick: navigate to the closest valid launch position, then shoot.
    // Left bumper + A/B/X/Y or d-pad: navigate to that exact valid position, then shoot.
    private static final PoseFactory POSES = PoseFactory.degrees();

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

    // ---- Valid launch positions ----
    // The left-stick launchMode navigates to whichever of these is closest to the
    // robot.  Dedicated controls always navigate to their exact position.
    // "Start" tolerance is the lax gate for when launching is reasonable.
    // "Target" tolerance is the tight deadband for actively driving to the dot.
    private static final double LAUNCH_START_POSITION_TOLERANCE_IN = 0.5;
    private static final double LAUNCH_START_HEADING_TOLERANCE_DEG = 0.1;
    private static final double LAUNCH_TARGET_POSITION_TOLERANCE_IN = 0.5;
    private static final double LAUNCH_TARGET_HEADING_TOLERANCE_DEG = 0.1;

    private static final ValidLaunchPosition[] VALID_LAUNCH_POSITIONS = {
            new ValidLaunchPosition("left1", POSES.of(21.9, 14.5, 57.00)),
            new ValidLaunchPosition("right2", POSES.of(94.3, 25.7, 140.4)),
            new ValidLaunchPosition("invRight1", POSES.of(93.75, 119.23, 213.86)),
            new ValidLaunchPosition("invLeft2", POSES.of(17.64, 116.68, 336.00)),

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
    private DigitalChannel laserInput;

    private Servo flowerIntake;
    // Laser launch detection: HIGH then LOW = one ball launched
    private boolean laserPreviouslyHigh = false;
    private int laserBallsShot = 0;


    private double targetFlyWheelVelocity = FLYWHEEL_VELOCITY;
    private double LOCK = -1;
    //CHANGE LOCK TO 1

    private boolean SPIN = false;
    private boolean wasAPressed = false;
    private boolean wasRightBumperPressed = false;

    // ---- Flower intake toggle (right stick button) ----
    private boolean flowerIntakeOpen = false;
    private boolean wasFlowerButtonPressed = false;

    // ---- Launch mode state ----
    private enum LaunchState {
        IDLE,
        NAVIGATING,
        SHOOTING
    }

    private boolean launchMode = false;
    private LaunchState launchState = LaunchState.IDLE;
    private boolean wasLaunchButtonPressed = false;
    private boolean wasShootTriggerPressed = false;
    private boolean shootTriggerHeld = false;
    private boolean shootRequiresTriggerHeld = false;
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

    //Shooting Counter Fields
    boolean stateHigh = false;

    boolean detected = false;

    // Loop timing
    private long lastLoopNs = -1;
    private double loopTimeSec = 0.0;



    /**
     * This function is executed when this Op Mode is selected from the Driver Station.
     */
    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants_New.create(hardwareMap);

        //CHANGE THIS AFTER TESTING
        follower.setPose(OpModeStorage.autonomousEndPose);

        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        rubber = hardwareMap.get(DcMotor.class, "rubber");
        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");
        flowerIntake = hardwareMap.get(Servo.class, "flowerIntake");
        laserInput = hardwareMap.get(DigitalChannel.class, "launchSensor");

        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
        intakeWheel.setDirection(DcMotor.Direction.REVERSE);
        

        launchStatus = "Ready";

        //Flywheel PIDF Coefficients Integration
        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        FlyWheel.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        FlyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FlyWheel.setDirection(DcMotorSimple.Direction.FORWARD);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        FlyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

    }

    @Override
    public void init_loop() {
        telemetry.addData("Status", "Ready");
        telemetry.update();
    }

    @Override
    public void loop() {
        long nowNs = System.nanoTime();
        if (lastLoopNs >= 0) {
            loopTimeSec = (nowNs - lastLoopNs) / 1_000_000_000.0;
        }
        lastLoopNs = nowNs;

        stateHigh= laserInput.getState();
        detected = stateHigh;

        // Active-HIGH: HIGH means an object is detected
        // Track one sequence of HIGH then LOW as a ball launch.
        if (detected) {
            laserPreviouslyHigh = true;
        } else if (laserPreviouslyHigh) {
            laserBallsShot++;
            laserPreviouslyHigh = false;
        }



        handleShootTrigger();
        handleLaunchButton();

        boolean shooting = launchSequenceCommand != null && launchSequenceCommand.isScheduled();

        if (shooting) {
            launchState = LaunchState.SHOOTING;
            // Shoot command controls feed/rubber; keep drivetrain stopped.
            follower.stop();
        } else if (launchMode) {
            updateLaunchMode();
        } else {
            runManualControl();
        }

        // Keep intake, flywheel, and rubber running for the entire teleop.
        intakeWheel.setPower(0.6);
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
        intakeWheel.setPower(0.6);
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

    private void start_motors() {
        // Run intake, flywheel, and rubber for the entire teleop.
        intakeWheel.setPower(-1);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
        rubber.setPower(RUBBER_POWER);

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

        // Don't fight the orient drive mode while a sequence is active.
        if (launchMode) {
            stopOrientMode("shoot sequence started");
        }

        launchState = LaunchState.SHOOTING;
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
        if (gamepad1.x) {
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
        launchState = LaunchState.NAVIGATING;
        dedicatedLaunchPosition = dedicated;
        activeLaunchPosition = dedicated != null
                ? dedicated
                : findClosestValidPosition(follower.pose());
        launchStatus = activeLaunchPosition == null
                ? "No valid launch position"
                : "Orient: navigating to " + activeLaunchPosition.name;
        navigationStartMs = now;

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
        if (launchState != LaunchState.SHOOTING) {
            launchState = LaunchState.IDLE;
        }
        activeLaunchPosition = null;
        dedicatedLaunchPosition = null;
        launchStatus = reason;
        follower.stop();
    }

    private void cancelLaunchMode(String reason) {
        stopOrientMode("Canceled: " + reason);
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
        telemetry.addData("Loop time (s)", "%.4f", loopTimeSec);
        telemetry.addData("LOCK", LOCK);
        telemetry.addData("Balls Shot (laser)", laserBallsShot);
        telemetry.addData("Ball Detected",detected );
        telemetry.addData("Target Velocity", targetFlyWheelVelocity);
        telemetry.addData("Actual Velocity", FlyWheel.getVelocity());
        telemetry.addData("FlyWheel SPIN (A toggle)", SPIN);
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
    }
}
