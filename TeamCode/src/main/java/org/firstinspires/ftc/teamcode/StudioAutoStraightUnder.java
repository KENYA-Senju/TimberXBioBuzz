//package org.firstinspires.ftc.teamcode;
//
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.commands.Commands.instant;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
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
//
//import org.firstinspires.ftc.teamcode.pedro.Constants_New;
//
//@Autonomous(name = "StudioAutoStraightUnder", group = "Competition-Ready")
//public class StudioAutoStraightUnder extends OpMode {
//    private Follower follower;
//
//    // external hardware
//    private DcMotor feedToFlyWheel;
//    private DcMotorEx FlyWheel;
//    private DcMotor intakeWheel;
//    private CRServo leftIntake;
//    private CRServo rightIntake;
//    private DcMotor rubber;
//
//    // ---- Shooter tuning ----
//    private static final double FLYWHEEL_VELOCITY = 1100.0;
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
//    // Poses / paths
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//    private final Pose start = poseFactory.of(57, 9, 0);
//    private final Pose strafeRight = poseFactory.of(62, 9, 0);
//    private final Pose forward = poseFactory.of(62, 101, 0);
//    private final Pose strafeLeft = poseFactory.of(5, 101, 0);
//
//    public Path pathToStrafeRight() {
//        return Paths.line(start, strafeRight).constant(strafeRight);
//    }
//
//    public Path pathForward() {
//        return Paths.line(strafeRight, forward).constant(forward);
//    }
//
//    public Path pathStrafeLeft() {
//        return Paths.line(forward, strafeLeft).constant(strafeLeft);
//    }
//
//    // Runtime state for shoot() (reset every time the command starts)
//    private int ballLaunch;
//    private int atSpeedCount;
//    private long shootStartMs;
//    private long stepStartMs;
//    private long feedStartMs;
//    private double peakVelocity;
//    private boolean feeding;
//    private boolean shootAborted;
//
//    private Command shoot() {
//        return Command.build()
//                .setStart(() -> {
//                    long now = System.currentTimeMillis();
//
//                    ballLaunch = 0;
//                    atSpeedCount = 0;
//                    shootStartMs = now;
//                    stepStartMs = now;
//                    feedStartMs = 0;
//                    peakVelocity = 0;
//                    feeding = false;
//                    shootAborted = false;
//
//                    rubber.setPower(0);
//                    FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
//                })
//                .setExecute(() -> {
//                    long now = System.currentTimeMillis();
//
//                    if (now - shootStartMs >= SHOOT_TIMEOUT_MS) {
//                        abortProgram();
//                        return;
//                    }
//
//                    if (now - stepStartMs >= STEP_TIMEOUT_MS) {
//                        abortProgram();
//                        return;
//                    }
//
//                    double velocity = FlyWheel.getVelocity();
//
//                    telemetry.addData("Balls launched", ballLaunch);
//                    telemetry.addData("Feeding", feeding);
//
//                    if (!feeding) {
//                        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
//
//                        boolean inRange =
//                                velocity >= FLYWHEEL_VELOCITY - SHOOT_VELOCITY_TOLERANCE
//                                        && velocity <= FLYWHEEL_VELOCITY + SHOOT_VELOCITY_TOLERANCE;
//
//                        boolean minSpinupElapsed = (now - stepStartMs) >= MIN_SPINUP_MS;
//                        if (inRange && minSpinupElapsed) {
//                            atSpeedCount++;
//                        } else {
//                            atSpeedCount = 0;
//                        }
//
//                        telemetry.addData("Flywheel Velocity", velocity);
//                        telemetry.addData("At-speed loops", atSpeedCount);
//
//                        if (atSpeedCount >= AT_SPEED_LOOPS) {
//                            feeding = true;
//                            feedStartMs = now;
//                            stepStartMs = now;
//                            peakVelocity = velocity;
//                            atSpeedCount = 0;
//
//                            feedToFlyWheel.setPower(SHOOT_FEED_POWER);
//                            rubber.setPower(RUBBER_POWER);
//                        }
//                        return;
//                    }
//
//                    if (velocity > peakVelocity) {
//                        peakVelocity = velocity;
//                    }
//
//                    boolean ballLeft = (peakVelocity - velocity) >= FLYWHEEL_DROP_THRESHOLD;
//                    boolean ballTimedOut = (now - feedStartMs) >= BALL_FEED_TIMEOUT_MS;
//
//                    if (ballLeft || ballTimedOut) {
//                        ballLaunch++;
//                        feeding = false;
//                        stopShootingMotors();
//
//                        stepStartMs = now;
//                        atSpeedCount = 0;
//                    }
//                })
//                .setDone(() -> ballLaunch >= BALLS_TO_SHOOT || shootAborted)
//                .setEnd(endCondition -> {
//                    stopShootingMotors();
//                    if (!shootAborted) {
//                        rubber.setPower(RUBBER_POWER);
//                    }
//                });
//    }
//
//    private void stopShootingMotors() {
//        feedToFlyWheel.setPower(0);
//        rubber.setPower(0);
//    }
//
//    private void abortProgram() {
//        shootAborted = true;
//        stopMechanisms();
//        requestOpModeStop();
//    }
//
//    private Command autoRoutine() {
//        return sequential(
//                shoot(),
//                follow(follower, pathToStrafeRight()),
//                follow(follower, pathForward()),
//                follow(follower, pathStrafeLeft()),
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
//
//        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
//    }
//
//    @Override
//    public void start() {
//        schedule(autoRoutine());
//    }
//
//    @Override
//    public void loop() {
//        follower.update();
//        Scheduler.execute();
//        telemetry.update();
//    }
//
//    private void stopMechanisms() {
//        intakeWheel.setPower(0);
//        rubber.setPower(0);
//        leftIntake.setPower(0);
//        rightIntake.setPower(0);
//        FlyWheel.setVelocity(0);
//        feedToFlyWheel.setPower(0);
//    }
//}
