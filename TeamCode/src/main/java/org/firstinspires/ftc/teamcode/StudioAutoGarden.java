//package org.firstinspires.ftc.teamcode;
//
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.commands.Commands.instant;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//import static com.pedropathing.ivy.commands.Commands.waitMs;
//
//
//import com.pedropathing.api.Paths;
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.hardware.CRServo;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.PIDFCoefficients;
//
//import org.firstinspires.ftc.teamcode.pedro.Constants_New;
//
//@Autonomous(name = "StudioAutoGarden", group = "Competition-Ready")
//public class StudioAutoGarden extends OpMode {
//    // ---------------------------------------------------------------------
//    // Hardware
//    // ---------------------------------------------------------------------
//    private Follower follower;
//    private DcMotor feedToFlyWheel;
//    private DcMotorEx FlyWheel;
//    private DcMotor intakeWheel;
//    private CRServo leftIntake;
//    private CRServo rightIntake;
//    private DcMotor rubber;
//
//    // AprilTag vision (used for alliance detection + later hive/tag checks)
//    private GoalTagVision goalTagVision;
//    private static final String CAMERA_NAME = "webcam 1";
//
//    // ---------------------------------------------------------------------
//    // Shooter tuning (automatic, teleop-style logic)
//    // ---------------------------------------------------------------------
//    private static final double FLYWHEEL_VELOCITY = 1020.0; // use Teleop velocity
//    private static final int BALLS_TO_SHOOT = 4;
//    private static final double SHOOT_VELOCITY_TOLERANCE = 10.0;
//    private static final double SHOOT_FEED_POWER = -0.5;
//    private static final double RUBBER_POWER = -0.5;
//    private static final double FLYWHEEL_DROP_THRESHOLD = 100.0;
//    private static final long MIN_SPINUP_MS = 250;
//    private static final int AT_SPEED_LOOPS = 5;
//    private static final long STEP_TIMEOUT_MS = 5000;
//    private static final long BALL_FEED_TIMEOUT_MS = 3000;
//    private static final long SHOOT_TIMEOUT_MS = 20000;
//
//    // Flywheel PIDF (consistent with StudioTeleop)
//    private static final double P = 180.000;
//    private static final double F = 18.1579;
//
//    // NEW (auto): once feeding starts, keep feedToFlyWheel spinning at -0.5
//    // until this many seconds have elapsed (then the shoot command ends).
//    // This makes feeding time-based/automatic instead of trigger-held.
//    private static final double FEED_RUN_SECONDS = 3.5;
//
//    // If true, end the shoot command after FEED_RUN_SECONDS of feeding even if
//    // ball-drop count is lower than BALLS_TO_SHOOT.
//    private static final boolean END_SHOOT_BY_FEED_TIMER = true;
//
//    // ---------------------------------------------------------------------
//    // Shoot runtime state
//    // ---------------------------------------------------------------------
//    private int ballLaunch;
//    private int atSpeedCount;
//    private long shootStartMs;
//    private long stepStartMs;
//    private long feedStartMs;
//    private double peakVelocity;
//    private boolean feeding;
//    private boolean shootAborted;
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    private final Pose start = poseFactory.of(57, 9, 90);
//    private final Pose point1 = poseFactory.of(21.9, 14.5, 57);
//    private final Pose point2Start = poseFactory.of(21.9, 14.5, 54.1);
//    private final Pose point2 = poseFactory.of(9.8599, 14.2382, 270);
//    private final Pose point3 = poseFactory.of(9.7476, 8.2582, -91.0764);
//    private final Pose point4Start = poseFactory.of(9.7476, 8.2582, 270);
//    private final Pose point4 = poseFactory.of(21.9, 14.5, 90);
//    private final Pose point5Start = poseFactory.of(21.9, 14.5, 90);
//    private final Pose point5 = poseFactory.of(17.64, 116.68, 336);
//
//    public Path path1() {
//        return Paths.line(start, point1).linear(start, point1);
//    }
//
//    public Path path2() {
//        return Paths.line(point2Start, point2).linear(point2Start, point2);
//    }
//
//    public Path path3() {
//        return Paths.line(point2, point3).tangent();
//    }
//
//    public Path path4() {
//        return Paths.line(point4Start, point4).linear(point4Start, point4);
//    }
//
//    public Path path5() {
//        return Paths.line(point5Start, point5).linear(point5Start, point5);
//    }
//
//    // ---------------------------------------------------------------------
//    // SHOOT COMMAND (automatic, teleop-style state machine)
//    // ---------------------------------------------------------------------
//    /**
//     * Automatic launch sequence.
//     *
//     * Similar to StudioTeleop.shoot(), but:
//     * - no gamepad trigger hold logic
//     * - runs automatically once scheduled
//     * - once feeding starts, feedToFlyWheel stays at SHOOT_FEED_POWER (-0.5)
//     *   until FEED_RUN_SECONDS elapses (timer-based), then the command ends.
//     *
//     * Tuning knobs:
//     * - FEED_RUN_SECONDS: how long to keep feeding at -0.5
//     * - END_SHOOT_BY_FEED_TIMER: true = end by timer; false = end by ball count
//     */
//    private Command shoot() {
//        return Command.build()
//                .setStart(() -> {
//                    long now = System.currentTimeMillis();
//
//                    ballLaunch = 0;
//                    atSpeedCount = 0;
//                    shootStartMs = now;
//                    stepStartMs = now;
//                    feedStartMs = 0;      // used as "feed phase start" timestamp
//                    peakVelocity = 0;
//                    feeding = false;
//                    shootAborted = false;
//
//                    // Spin up flywheel; keep gate closed until at-speed.
//                    stopFeedGate();
//                    rubber.setPower(0);
//                    FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
//                })
//                .setExecute(() -> {
//                    long now = System.currentTimeMillis();
//
//                    // Overall safety timeout.
//                    if (now - shootStartMs >= SHOOT_TIMEOUT_MS) {
//                        shootAborted = true;
//                        return;
//                    }
//
//                    // Step timeout (spin-up phase or feeding phase).
//                    if (now - stepStartMs >= STEP_TIMEOUT_MS) {
//                        shootAborted = true;
//                        return;
//                    }
//
//                    double velocity = FlyWheel.getVelocity();
//                    telemetry.addData("Shoot/balls", ballLaunch);
//                    telemetry.addData("Shoot/feeding", feeding);
//                    telemetry.addData("Shoot/vel", velocity);
//
//                    if (!feeding) {
//                        // SPIN-UP PHASE (teleop-style): wait for stable at-speed samples.
//                        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
//                        rubber.setPower(RUBBER_POWER); // keep transfer ready
//
//                        boolean inRange =
//                                velocity >= FLYWHEEL_VELOCITY - SHOOT_VELOCITY_TOLERANCE
//                                        && velocity <= FLYWHEEL_VELOCITY + SHOOT_VELOCITY_TOLERANCE;
//                        boolean minSpinupElapsed = (now - stepStartMs) >= MIN_SPINUP_MS;
//
//                        if (inRange && minSpinupElapsed) {
//                            atSpeedCount++;
//                        } else {
//                            atSpeedCount = 0;
//                        }
//
//                        telemetry.addData("Shoot/atSpeedCount", atSpeedCount);
//
//                        if (atSpeedCount >= AT_SPEED_LOOPS) {
//                            // Start feeding. Feed stays ON until FEED_RUN_SECONDS elapses.
//                            feeding = true;
//                            feedStartMs = now;   // feed phase start (total feed timer)
//                            stepStartMs = now;   // reset step timeout for feed phase
//                            peakVelocity = velocity;
//                            atSpeedCount = 0;
//
//                            feedToFlyWheel.setPower(SHOOT_FEED_POWER); // -0.5
//                            rubber.setPower(RUBBER_POWER);
//                        }
//                        return;
//                    }
//
//                    // FEEDING PHASE (automatic / timer-based):
//                    // Keep feedToFlyWheel spinning at -0.5 the whole time.
//                    feedToFlyWheel.setPower(SHOOT_FEED_POWER);
//                    rubber.setPower(RUBBER_POWER);
//                    FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
//
//                    if (velocity > peakVelocity) {
//                        peakVelocity = velocity;
//                    }
//
//                    // Optional ball-launch detection (telemetry/count only).
//                    boolean ballLeft = (peakVelocity - velocity) >= FLYWHEEL_DROP_THRESHOLD;
//                    if (ballLeft) {
//                        ballLaunch++;
//                        peakVelocity = velocity; // reset peak so we can detect next drop
//                        telemetry.addData("Shoot/ballEvent", "drop");
//                    }
//
//                    long feedElapsedMs = now - feedStartMs;
//                    telemetry.addData("Shoot/feedElapsedMs", feedElapsedMs);
//
//                    boolean feedWindowDone = feedElapsedMs >= (long) (FEED_RUN_SECONDS * 1000.0);
//                    if (END_SHOOT_BY_FEED_TIMER && feedWindowDone) {
//                        // Timer-based end (requested). Mark done.
//                        if (ballLaunch < BALLS_TO_SHOOT) {
//                            ballLaunch = BALLS_TO_SHOOT;
//                        }
//                        feeding = false;
//                    } else if (!END_SHOOT_BY_FEED_TIMER && ballLaunch >= BALLS_TO_SHOOT) {
//                        // Ball-count end mode.
//                        feeding = false;
//                    }
//                })
//                .setDone(() -> {
//                    if (shootAborted) return true;
//                    if (END_SHOOT_BY_FEED_TIMER) {
//                        // Done when feed phase has started and then completed by timer.
//                        return feedStartMs > 0 && !feeding && ballLaunch >= BALLS_TO_SHOOT;
//                    }
//                    return ballLaunch >= BALLS_TO_SHOOT;
//                })
//                .setEnd(interrupted -> {
//                    // After shooting, return to continuous opmode-run defaults.
//                    stopFeedGate();
//                    rubber.setPower(0);
//                    intakeWheel.setPower(-1);
//                    feedToFlyWheel.setPower(-0.5);
//                    FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
//
//                    telemetry.addData("Shoot/aborted", shootAborted);
//                    telemetry.addData("Shoot/ballsLaunched", ballLaunch);
//                });
//    }
//
//    private Command autoRoutine() {
//        return sequential(
//                follow(follower, path1()),
//                shoot(),
//                follow(follower, path2()),
//                follow(follower, path3()),
//                waitMs(2000),
//                follow(follower, path4()),
//                follow(follower, path5()),
//                shoot(),
//                instant(this::stopMechanisms)
//        );
//    }
//
//    @Override
//    public void init() {
//        Scheduler.reset();
//        follower = Constants_New.create(hardwareMap);
//        follower.setPose(start);
//        follower.update();
//
//        // Vision
//        goalTagVision = new GoalTagVision(hardwareMap, CAMERA_NAME);
//
//        // Intake / transfer / shooter hardware
//        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
//        intakeWheel.setDirection(DcMotor.Direction.REVERSE);
//        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
//        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
//        rubber = hardwareMap.get(DcMotor.class, "rubber");
//
//        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");
//        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
//        FlyWheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        FlyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        FlyWheel.setDirection(DcMotorSimple.Direction.FORWARD);
//        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
//        FlyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
//
//        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
//
//        telemetry.addData("Auto", "StudioAutoGarden");
//        telemetry.addData("Camera", CAMERA_NAME);
//        telemetry.addData("Start pose", start);
//        telemetry.update();
//    }
//
//    @Override
//    public void start() {
//        // Run intake, feed, and flywheel for the entire opmode from the start.
//        intakeWheel.setPower(-1);
//        feedToFlyWheel.setPower(-0.5);
//        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
//        schedule(autoRoutine());
//    }
//
//    @Override
//    public void loop() {
//        follower.update();
//
//        OpModeStorage.autonomousEndPose = follower.pose();
//        Scheduler.execute();
//
//        // Keep intake, feed, and flywheel running for the entire opmode.
//        intakeWheel.setPower(-1);
//        feedToFlyWheel.setPower(-0.5);
//        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
//
//        telemetry.addData("Pose X", follower.pose().x());
//        telemetry.addData("Pose Y", follower.pose().y());
//        telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
//        telemetry.addData("Flywheel vel", FlyWheel != null ? FlyWheel.getVelocity() : 0.0);
//        telemetry.update();
//    }
//
//    @Override
//    public void stop() {
//        stopMechanisms();
//        if (goalTagVision != null) {
//            goalTagVision.close();
//        }
//        if (follower != null) {
//            follower.stop();
//        }
//    }
//
//    private void stopFeedGate() {
//        feedToFlyWheel.setPower(0);
//    }
//
//    private void stopShootingMotors() {
//        feedToFlyWheel.setPower(0);
//        rubber.setPower(0);
//    }
//
//    private void stopMechanisms() {
//        intakeWheel.setPower(0);
//        rubber.setPower(0);
//        leftIntake.setPower(0);
//        rightIntake.setPower(0);
//        if (FlyWheel != null) {
//            FlyWheel.setVelocity(0);
//        }
//        if (feedToFlyWheel != null) {
//            feedToFlyWheel.setPower(0);
//        }
//    }
//}
