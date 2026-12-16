//package org.firstinspires.ftc.teamcode;
//
//import static com.pedropathing.api.Paths.curve;
//import static com.pedropathing.api.Paths.line;
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.commands.Commands.instant;
//import static com.pedropathing.ivy.commands.Commands.waitMs;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.pedropathing.paths.interpolator.Interpolator;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.hardware.CRServo;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//
//import org.firstinspires.ftc.teamcode.pedro.Constants_New;
//
//@Autonomous
//public class StudioAutoSlantFar extends OpMode {
//    private Follower follower;
//    // external hardware (mirrors wdmMecanum_pedro)
//    private DcMotor feedToFlyWheel;
//    private DcMotorEx FlyWheel;
//    private DcMotor intakeWheel;
//    private CRServo leftIntake;
//    private CRServo rightIntake;
//    private DcMotor rubber;
//
//
//    // hardware power / velocity held for the whole autonomous
//    private static final double INTAKE_POWER = -1.0;
//    private static final double RUBBER_POWER = -0.5;
//    private static final double FLYWHEEL_VELOCITY = 1100.0;
//    // Seconds to keep intake powers running after the 2nd path finishes.
//    private static final double INTAKE_DELAY = 1.5;
//    private final PoseFactory p = PoseFactory.degrees();
//    // our poses
//    private final Pose start1 = p.of(57, 9, 90);
//    private final Pose start2 = p.of(67, 9, 90);
//    private final Pose park1 = p.of(10, 96, 118);
//    private final Pose park2 = p.of(11, 96, 0);
//
//    private final Pose start = p.of(25.5, 9, 35);
//
//    public Path path1() {
//        return line(start, point3).linear(start, point3);
//    }
//    private final Pose path2 = p.of(9.250, 10.50, -90);
//
//    // x bumped right to clear the left wall (robot hit wall near x~21.5 on a straight approach).
//    private final Pose point3 = p.of(24.0, 95.1533, -63.5856);
//    private final Pose point3Control1 = p.of(27.941, 63.8822, 0);
//
//    // Hard limit for any single step (step 1 or step 2). Aborts the OpMode if exceeded.
//    private static final long STEP_TIMEOUT_MS = 5000; // 5 seconds
//
//    // Existing fallback: skip one ball if step 2 takes too long
//    private static final long BALL_FEED_TIMEOUT_MS = 3000;
//
//    // Overall shoot() timeout
//    private static final long SHOOT_TIMEOUT_MS = 20000;
//    // ---- Shooter tuning ----
//    private static final int BALLS_TO_SHOOT = 4;
//    private static final double SHOOT_VELOCITY_TOLERANCE = 10.0; // within 10 ticks/s
//    private static final double SHOOT_FEED_POWER = -0.5;
//
//    // A drop this large from the highest velocity seen counts as a ball launch.
//    private static final double FLYWHEEL_DROP_THRESHOLD = 100.0;
//
//    // Minimum time in step 1 before trusting at-speed readings (filters startup noise).
//    private static final long MIN_SPINUP_MS = 250;
//
//    // Consecutive in-range velocity samples required before feeding.
//    private static final int AT_SPEED_LOOPS = 5;
//
//    // Runtime state for shoot() (reset every time the command starts)
//    private int ballLaunch;
//    private int atSpeedCount;
//    private long shootStartMs;
//
//    private long stepStartMs;
//    private long feedStartMs;
//    private double peakVelocity;
//    private boolean feeding;
//    private boolean shootAborted;
//
//
//
//   /* public Path path1() {
//        // Pedro's `linear` heading interpolation takes the shortest signed turn,
//        // and an exact 180° delta (90° -> -90°) resolves to -180° (clockwise).
//        // Splitting it into two 90° steps forces the turn counter-clockwise.
//        Interpolator ccwTurn = Interpolator.piecewise()
//                .until(0.5, Interpolator.linear(start.heading(), Math.toRadians(180)))
//                .until(1.0, Interpolator.linear(Math.toRadians(180), path1.heading()));
//        return curve(start, path1Control1, path1).heading(ccwTurn);
//    }*/
//
////    public Path path2(){
////        return line(path1, path2)
////                .constant(path2)
////                .with(Constants_New.foresightConfig.maxPathSpeed.at(0.25));
////    }
//    public Path path3() {
//        return curve(path2, point3Control1, point3).reverseTangent();
//    }
//
//    // A path starting in front of the up hive, turn toward parking zone, drive to parking zone then park facing into the field.
//    private Path turn() {
//        return line(start1, start2).linear(start1, start2);
//    }
//    private Path toPark() {
//        return line(start2, park1).linear(start2, park1);
//    }
//    private Path park() {return line(park1, park2).linear(park1, park2); }
//    private Command shoot() {
//        return Command.build()
//                .setStart(() -> {
//                    long now = System.currentTimeMillis();
//
//                    ballLaunch = 0;
//                    atSpeedCount = 0;
//                    shootStartMs = now;
//                    stepStartMs = now;      // Step 1 starts now
//                    feedStartMs = 0;
//                    peakVelocity = 0;
//                    feeding = false;
//                    shootAborted = false;
//
//                    // Keep the rubber feed wheel off until the launcher is up to speed.
//                    rubber.setPower(0);
//
//                    FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
//                })
//                .setExecute(() -> {
//                    long now = System.currentTimeMillis();
//
//                    // Overall timeout: end the program immediately.
//                    if (now - shootStartMs >= SHOOT_TIMEOUT_MS) {
//                        abortProgram();
//                        return;
//                    }
//
//                    // Any single step taking too long: end the program immediately.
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
//                    // Step 1: spin up / spin back up.
//                    if (!feeding) {
//                        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
//
//                        boolean inRange =
//                                velocity >= FLYWHEEL_VELOCITY - SHOOT_VELOCITY_TOLERANCE
//                                        && velocity <= FLYWHEEL_VELOCITY + SHOOT_VELOCITY_TOLERANCE;
//
//                        // Ignore startup noise right after the motor is commanded.
//                        boolean minSpinupElapsed = (now - stepStartMs) >= MIN_SPINUP_MS;
//
//                        // Require several consecutive good samples, not just one.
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
//                            // Step 2 starts now.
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
//                    // Step 2: watch for the sudden velocity drop.
//                    if (velocity > peakVelocity) {
//                        peakVelocity = velocity;
//                    }
//
//                    boolean ballLeft =
//                            (peakVelocity - velocity) >= FLYWHEEL_DROP_THRESHOLD;
//
//                    // Soft fallback: skip this ball and start the next loop.
//                    boolean ballTimedOut =
//                            (now - feedStartMs) >= BALL_FEED_TIMEOUT_MS;
//
//                    if (ballLeft || ballTimedOut) {
//                        ballLaunch++;
//                        feeding = false;
//                        stopShootingMotors();
//
//                        // Next execute() starts step 1 again.
//                        stepStartMs = now;
//                        atSpeedCount = 0;
//                    }
//                })
//                .setDone(() -> ballLaunch >= BALLS_TO_SHOOT || shootAborted)
//                .setEnd(endCondition -> {
//                    stopShootingMotors();
//
//                    // Resume the intake/transfer after a normal shoot.
//                    if (!shootAborted) {
//                        rubber.setPower(RUBBER_POWER);
//                    }
//                });
//    }
//    private Command prepareIntake() {
//        return instant(() -> {
//            intakeWheel.setPower(-1);
//            leftIntake.setPower(1);
//            rightIntake.setPower(-1);
//        });
//    }
//    private void stopShootingMotors() {
//        feedToFlyWheel.setPower(0);
//        rubber.setPower(0);
//    }
//    private void abortProgram() {
//        shootAborted = true;
//
//        // Stop all hardware before ending the OpMode.
//        stopMechanisms();
//
//        // Ends the OpMode at the end of the current loop() iteration.
//        requestOpModeStop();
//    }
//    // This sequence puts all three paths together in order.
//    private Command autoRoutine() {
//        return sequential(
//                shoot(),
//                follow(follower, path1()),
//                instant(this::stopMechanisms)
//        );
//    }
//    @Override
//    public void init() {
//        // Initialize the follower and set the starting position.
//        Scheduler.reset();
//        follower = Constants_New.create(hardwareMap);
//        follower.setPose(start);
//        follower.update();
//        // Initialize all external hardware (mirrors wdmMecanum_pedro).
//        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
//        intakeWheel.setDirection(DcMotor.Direction.REVERSE);
//        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
//        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
//        rubber = hardwareMap.get(DcMotor.class, "rubber");
//        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");
//        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
//        FlyWheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
//        FlyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        // Initialize feedToFlyWheel, but do not give it power.
//        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
//    }
//    // The start routine runs once.
//    @Override
//    public void start() {
//        schedule(autoRoutine());
//        // Run hardware for the entire autonomous, until all paths are completed.
////        startMechanisms();
//    }
//
//    @Override
//    public void loop() {
//        follower.update();
//        Scheduler.execute();
//        telemetry.update();
//    }
//
//    // Power intake/rubber and servos, and spin up the flywheel, for the whole routine.
//    private void startMechanisms() {
//        intakeWheel.setPower(INTAKE_POWER);
//        rubber.setPower(RUBBER_POWER);
//        leftIntake.setPower(1);
//        rightIntake.setPower(-1);
//        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
//    }
//
//    // Stop all hardware once all paths are completed.
//    private void stopMechanisms() {
//        intakeWheel.setPower(0);
//        rubber.setPower(0);
//        leftIntake.setPower(0);
//        rightIntake.setPower(0);
//        FlyWheel.setVelocity(0);
//        feedToFlyWheel.setPower(0);
//    }
//}
