package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.pedro.Constants_New;

@Autonomous(name = "StudioAutoSlantOffset", group = "Competition-Ready")
public class StudioAutoSlantOffset extends OpMode {
    private Follower follower;

    // external hardware (mirrors wdmSlantFar)
    private DcMotor feedToFlyWheel;
    private DcMotorEx FlyWheel;
    private DcMotor intakeWheel;
    private CRServo leftIntake;
    private CRServo rightIntake;
    private DcMotor rubber;

    // ---- Shooter / launch sequence tuning (ported from StudioTeleop) ----
    private static final double FLYWHEEL_VELOCITY = 1020.0;
    private static final int BALLS_TO_SHOOT = 4;
    private static final double SHOOT_VELOCITY_TOLERANCE = 10.0;
    private static final double SHOOT_FEED_POWER = -1.0;   // launch/feed direction
    private static final double RUBBER_POWER = -0.5;
    private static final double FLYWHEEL_DROP_THRESHOLD = 100.0;
    private static final long MIN_SPINUP_MS = 250;
    private static final int AT_SPEED_LOOPS = 10;
    private static final long STEP_TIMEOUT_MS = 5000;
    private static final long BALL_FEED_TIMEOUT_MS = 3000;
    private static final long SHOOT_TIMEOUT_MS = 20000;

    // Keep mechanisms running all the time (ported from StudioTeleop).
    private static final double FEED_GATE_IDLE_POWER = 1; // default reverse/hold when not feeding

    // Flywheel PIDF (ported from StudioTeleop for consistent velocity control)
    private static final double FLYWHEEL_P = 180.000;
    private static final double FLYWHEEL_F = 18.1579;

    // Poses / path (as provided)
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose start = p.of(25.13,11.41,54.1);

    private final Pose point1 = p.of(14.8636, 20.7899, 90);
    private final Pose point2 = p.of(14.9175, 89.4151, 90);
    private final Pose point3Start = p.of(14.9175, 89.4151, 90);
    private final Pose point3 = p.of(14.8942, 96.0943, 0);

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }
    // ---- shoot() runtime state (ported from StudioTeleop) ----
    private int ballLaunch;
    private int atSpeedCount;
    private long shootStartMs;
    private long stepStartMs;
    private long feedStartMs;
    private double peakVelocity;
    private boolean feeding;
    private boolean shootAborted;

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

                    // Keep rubber/flywheel running continuously; gate stays in idle until at-speed.
                    rubber.setPower(RUBBER_POWER);
                    FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
                    feedToFlyWheel.setPower(FEED_GATE_IDLE_POWER);
                })
                .setExecute(() -> {
                    long now = System.currentTimeMillis();

                    if (now - shootStartMs >= SHOOT_TIMEOUT_MS) {
                        shootAborted = true;
                        return;
                    }

                    if (now - stepStartMs >= STEP_TIMEOUT_MS) {
                        shootAborted = true;
                        return;
                    }

                    double velocity = FlyWheel.getVelocity();

                    // Keep core systems active at all times (TeleOp-style).
                    FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
                    rubber.setPower(RUBBER_POWER);

                    telemetry.addData("Balls launched", ballLaunch);
                    telemetry.addData("Feeding", feeding);

                    if (!feeding) {
                        // Hold/reverse gate while spinning up so balls don't feed early.
                        feedToFlyWheel.setPower(FEED_GATE_IDLE_POWER);

                        boolean inRange =
                                velocity >= FLYWHEEL_VELOCITY - SHOOT_VELOCITY_TOLERANCE
                                        && velocity <= FLYWHEEL_VELOCITY + SHOOT_VELOCITY_TOLERANCE;

                        // Ignore startup noise right after the motor is commanded.
                        boolean minSpinupElapsed = (now - stepStartMs) >= MIN_SPINUP_MS;

                        // Require several consecutive good samples, not just one.
                        if (inRange) {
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

                        // Next execute() starts step 1 again.
                        stepStartMs = now;
                        atSpeedCount = 0;
                    }
                })
                .setDone(() -> ballLaunch >= BALLS_TO_SHOOT || shootAborted)
                .setEnd(endCondition -> {
                    stopFeedGate();
                    rubber.setPower(RUBBER_POWER);
                    FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
                });
    }

    private void stopFeedGate() {
        // TeleOp-style: keep the gate spinning opposite when not actively feeding.
        feedToFlyWheel.setPower(FEED_GATE_IDLE_POWER);
    }

    private Command autoRoutine() {
        return sequential(
                shoot(),
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                instant(this::stopMechanisms)
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants_New.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
        intakeWheel.setDirection(DcMotor.Direction.REVERSE);
        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        rubber = hardwareMap.get(DcMotor.class, "rubber");

        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");
        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        FlyWheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FlyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FlyWheel.setDirection(DcMotorSimple.Direction.FORWARD);
        FlyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(FLYWHEEL_P, 0, 0, FLYWHEEL_F));

        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
    }

    @Override
    public void start() {
        // Start flywheel spin-up immediately; shoot() will only feed once it's at speed.
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
        startMechanisms();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();

        // Keep core systems active at all times (TeleOp-style), even between/after commands.
        intakeWheel.setPower(-1);
        rubber.setPower(RUBBER_POWER);
        leftIntake.setPower(1);
        rightIntake.setPower(-1);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);

        OpModeStorage.autonomousEndPose = follower.pose();
        Scheduler.execute();
        telemetry.update();
    }

    // Power intake/rubber and servos, and spin up the flywheel, for the whole routine.
    private void startMechanisms() {
        intakeWheel.setPower(-1);
        rubber.setPower(RUBBER_POWER);
        leftIntake.setPower(1);
        rightIntake.setPower(-1);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
        // TeleOp-style: keep gate spinning opposite when not feeding.
        feedToFlyWheel.setPower(FEED_GATE_IDLE_POWER);
    }

    private void stopMechanisms() {
        intakeWheel.setPower(0);
        rubber.setPower(0);
        leftIntake.setPower(0);
        rightIntake.setPower(0);
        FlyWheel.setVelocity(0);
        feedToFlyWheel.setPower(0);
    }
}
