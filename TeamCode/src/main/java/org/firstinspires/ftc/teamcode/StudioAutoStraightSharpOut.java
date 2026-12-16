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
//@Autonomous(name = "StudioAutoStraightSharpOut", group = "Competition-Ready")
//public class StudioAutoStraightSharpOut extends OpMode {
//    private static final String CAMERA_NAME = "webcam 1"; // Logitech webcam configured as "webcam 1"
//    private static final long VISION_MAX_AGE_MS = 500;
//    private static final double RELOCALIZE_POSITION_THRESHOLD_IN = 2.0;
//    private static final double RELOCALIZE_HEADING_THRESHOLD_DEG = 4.0;
//
//    private Follower follower;
//    private GoalTagVision vision;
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
//
//    // Normal (hive level) launch/park path.
//    private final Pose startNormal = poseFactory.of(31.0969, 11.4217, 56);
//    private final Pose strafeLeftNormal = poseFactory.of(8, 11.4217, 56);
//    private final Pose endNormal = poseFactory.of(5.6357, 100.9314, 0);
//
//    // Tipped-hive scenario: launch from the opposite side (mirrored across field centerline y=72).
//    // Tune these poses on-field for your preferred opposite-side launch/park.
//    private final Pose startTipped = poseFactory.of(31.0969, 132.5783, 304);
//    private final Pose strafeLeftTipped = poseFactory.of(8, 132.5783, 304);
//    private final Pose endTipped = poseFactory.of(5.6357, 43.0686, 0);
//
//    // Selected at start() based on vision.
//    private Pose selectedStart = startNormal;
//    private Pose selectedStrafeLeft = strafeLeftNormal;
//    private Pose selectedEnd = endNormal;
//    private boolean hiveTipped = false;
//    private boolean hiveTippedKnown = false;
//    private double hiveTiltDeg = Double.NaN;
//    private String visionStatus = "No vision pose yet";
//
//    public Path pathStrafeLeft() {
//        return Paths.line(selectedStart, selectedStrafeLeft).linear(selectedStart, selectedStrafeLeft);
//    }
//
//    public Path pathToEnd() {
//        return Paths.line(selectedStrafeLeft, selectedEnd).linear(selectedStrafeLeft, selectedEnd);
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
//                follow(follower, pathStrafeLeft()),
//                follow(follower, pathToEnd()),
//                instant(this::stopMechanisms)
//        );
//    }
//
//    @Override
//    public void init() {
//        Scheduler.reset();
//        follower = Constants_New.create(hardwareMap);
//        follower.setPose(startNormal);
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
//
//        // BioBuzz AprilTag clusters via Logitech webcam ("webcam 1").
//        vision = new GoalTagVision(hardwareMap, CAMERA_NAME);
//    }
//
//    @Override
//    public void init_loop() {
//        updateVisionLocalization();
//        telemetry.addData("Camera", vision.isAvailable() ? CAMERA_NAME : "unavailable");
//        telemetry.addData("Vision status", visionStatus);
//        telemetry.addData("Hive tipped", hiveTippedKnown ? hiveTipped : "unknown (defaulting to normal)");
//        if (!Double.isNaN(hiveTiltDeg)) {
//            telemetry.addData("Hive tilt (deg)", "%.1f", hiveTiltDeg);
//        }
//        telemetry.update();
//    }
//
//    @Override
//    public void start() {
//        // Latch the vision decision at start so the selected path is stable.
//        updateVisionLocalization();
//        selectScenario();
//        follower.setPose(selectedStart);
//        follower.update();
//
//        schedule(autoRoutine());
//    }
//
//    @Override
//    public void loop() {
//        updateVisionLocalization();
//        follower.update();
//        Scheduler.execute();
//
//        telemetry.addData("Hive tipped", hiveTippedKnown ? hiveTipped : "unknown");
//        telemetry.addData("Vision status", visionStatus);
//        telemetry.addData("Selected start", selectedStart);
//        telemetry.addData("Selected end", selectedEnd);
//        telemetry.addData("Pose", follower.pose());
//        telemetry.update();
//    }
//
//    private void selectScenario() {
//        if (hiveTippedKnown && hiveTipped) {
//            // Hive is tipped: use opposite-side launch/park path.
//            selectedStart = startTipped;
//            selectedStrafeLeft = strafeLeftTipped;
//            selectedEnd = endTipped;
//        } else {
//            // Default to normal when no trustworthy vision is available.
//            selectedStart = startNormal;
//            selectedStrafeLeft = strafeLeftNormal;
//            selectedEnd = endNormal;
//        }
//    }
//
//    /**
//     * Uses BioBuzz AprilTag clusters (webcam 1) to:
//     * 1) detect whether the hive is tipped (cluster pose tilt solution), and
//     * 2) relocalize Pedro pose from the absolute field pose when a fresh cluster is visible.
//     *
//     * Cluster filtering is handled by GoalTagVision/BioBuzzField: only known 4-tag BIOBUZZ
//     * hive clusters (RED/BLUE, scoring/audience sides) are used.
//     */
//    private void updateVisionLocalization() {
//        if (vision == null || !vision.isAvailable()) {
//            visionStatus = vision == null ? "Vision not initialized" : "Camera unavailable: " + vision.getError();
//            return;
//        }
//
//        GoalTagVision.RobotFieldPose visionPose = vision.getRobotPose(VISION_MAX_AGE_MS);
//        if (visionPose == null) {
//            visionStatus = "No fresh HIVE cluster pose";
//            return;
//        }
//
//        hiveTipped = Math.abs(visionPose.hiveTiltDeg) >= BioBuzzField.LEVEL_TOLERANCE_DEG;
//        hiveTippedKnown = true;
//        hiveTiltDeg = visionPose.hiveTiltDeg;
//        visionStatus = "Using " + visionPose.label + " (" + visionPose.percentVisible + "%, tilt " + String.format("%.1f", hiveTiltDeg) + "deg)";
//
//        Pose corrected = poseFactory.of(visionPose.pedroX(), visionPose.pedroY(), visionPose.pedroHeadingDeg());
//        Pose current = follower.pose();
//        double positionError = Math.hypot(corrected.x() - current.x(), corrected.y() - current.y());
//        double headingError = Math.abs(normalizeDegrees(visionPose.pedroHeadingDeg() - Math.toDegrees(current.heading())));
//
//        // Avoid jitter from tiny tag/odometry disagreement.
//        if (positionError >= RELOCALIZE_POSITION_THRESHOLD_IN
//                || headingError >= RELOCALIZE_HEADING_THRESHOLD_DEG) {
//            follower.setPose(corrected);
//        }
//    }
//
//    private static double normalizeDegrees(double degrees) {
//        double wrapped = degrees % 360.0;
//        if (wrapped < -180.0) {
//            wrapped += 360.0;
//        } else if (wrapped > 180.0) {
//            wrapped -= 360.0;
//        }
//        return wrapped;
//    }
//
//    @Override
//    public void stop() {
//        stopMechanisms();
//        if (vision != null) {
//            vision.close();
//        }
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
