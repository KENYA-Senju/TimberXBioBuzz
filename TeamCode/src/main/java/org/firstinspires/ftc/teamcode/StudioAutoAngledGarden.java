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
//import java.util.List;
//
///**
// * StudioAutoAngledGarden
// *
// * Skeleton/organized auto for the "angled start + garden/flower" routine.
// * Same structure as StudioAutoPerpGarden, with a different start pose.
// * Fill in the TODO path/case blocks with your actual route.
// */
//@Autonomous(name = "StudioAutoAngledGarden", group = "Competition-Ready")
//public class StudioAutoAngledGarden extends OpMode {
//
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
//    private static final long GOAL_TAG_MAX_AGE_MS = 500;
//
//    // ---------------------------------------------------------------------
//    // Alliance state (set before first shot)
//    // ---------------------------------------------------------------------
//    private GoalTagVision.Alliance detectedAlliance = GoalTagVision.Alliance.UNKNOWN;
//    private String detectedAllianceName = "unknown"; // "red" | "blue" | "unknown"
//
//    // ---------------------------------------------------------------------
//    // Poses / field points (Pedro, degrees)
//    // ---------------------------------------------------------------------
//    private final PoseFactory p = PoseFactory.degrees();
//
//    // Start pose (confirmed)
//    private final Pose startPose = p.of(25.13, 11.41, 54.1);
//
//    // Named shooting positions (confirmed)
//    private final Pose closeSideShootPose = p.of(17.64, 116.68, 336.0);
//    private final Pose farSideShootPose = p.of(21.9, 14.5, 57.0);
//
//    // Intake/field poses (standing positions; adjust by a few inches as needed)
//    private final Pose closeFlowerPose = p.of(20, 48, 176);
//    private final Pose farFlowerPose = p.of(48.18, 121.98, 90.45);
//    private final Pose gardenPose = p.of(9.28, 14.97, 270.49);
//
//    // Opposite-side rule reference: y > 141.5/2 (70.75) is the "opposite/upper" side.
//    private static final double OPPOSITE_SIDE_Y_THRESHOLD = 141.5 / 2.0;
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
//    // NEW (auto): once feeding starts, keep feedToFlyWheel spinning at -0.5
//    // until this many seconds have elapsed (then the shoot command ends).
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
//    // ---------------------------------------------------------------------
//    // OpMode lifecycle
//    // ---------------------------------------------------------------------
//    @Override
//    public void init() {
//        Scheduler.reset();
//        follower = Constants_New.create(hardwareMap);
//        follower.setPose(startPose);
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
//
//        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
//
//        telemetry.addData("Auto", "StudioAutoAngledGarden");
//        telemetry.addData("Camera", CAMERA_NAME);
//        telemetry.addData("Start pose", startPose);
//        telemetry.addData("Alliance (init)", detectedAllianceName);
//        telemetry.update();
//    }
//
//    @Override
//    public void start() {
//        // Schedule the main routine. Fill in path blocks below.
//        schedule(autoRoutine());
//    }
//
//    @Override
//    public void loop() {
//        follower.update();
//        Scheduler.execute();
//
//        telemetry.addData("Alliance", detectedAllianceName);
//        telemetry.addData("Pose", follower.pose());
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
//    }
//
//    // ---------------------------------------------------------------------
//    // MAIN ROUTINE (organize cases here)
//    // ---------------------------------------------------------------------
//    private Command autoRoutine() {
//        // TODO: replace placeholders with your real paths/case logic.
//        // Recommended structure:
//        // 1) detect alliance before shooting
//        // 2) shoot preload
//        // 3) intake path (garden/close flower) based on selected option
//        // 4) drive to selected shooting pose
//        // 5) hive tipped check using alliance tag visibility/scorability
//        // 6) branch: tipped -> go to opposite-side named pose and shoot
//        //            not tipped -> shoot on spot
//        // 7) success/fail branch + park by time left
//        return sequential(
//                detectAllianceCommand(1500),
//
//                // --- Example placeholders (replace with your paths) ---
//                // follow(follower, pathStartToCloseFlower()),
//                // intakeForSeconds(1.0),
//                // follow(follower, pathCloseFlowerToFarSideShoot()),
//                // shootOrBranchBasedOnHive(),
//
//                instant(this::stopMechanisms)
//        );
//    }
//
//    // ---------------------------------------------------------------------
//    // APRILTAG / ALLIANCE LOGIC
//    // ---------------------------------------------------------------------
//
//    /**
//     * Scans current AprilTag targets and picks the closest one to the camera.
//     * "Closest" = smallest ftcPose.range (rangeIn). Tie-break: higher percentVisible.
//     * Sets detectedAlliance + detectedAllianceName when a RED/BLUE tag is found.
//     */
//    private void detectAllianceFromClosestTag() {
//        if (goalTagVision == null || !goalTagVision.isAvailable()) {
//            telemetry.addData("Alliance detect", "vision unavailable");
//            return;
//        }
//
//        List<GoalTagVision.GoalTarget> targets = goalTagVision.getGoalTargets(GOAL_TAG_MAX_AGE_MS);
//        GoalTagVision.GoalTarget closest = null;
//
//        for (GoalTagVision.GoalTarget target : targets) {
//            if (target == null || target.alliance == GoalTagVision.Alliance.UNKNOWN) {
//                continue;
//            }
//
//            if (closest == null
//                    || target.rangeIn < closest.rangeIn
//                    || (target.rangeIn == closest.rangeIn && target.percentVisible > closest.percentVisible)) {
//                closest = target;
//            }
//        }
//
//        if (closest != null) {
//            detectedAlliance = closest.alliance;
//            detectedAllianceName = allianceToName(detectedAlliance);
//
//            telemetry.addData("Alliance detected", detectedAllianceName);
//            telemetry.addData("Alliance tag", closest.label);
//            telemetry.addData("Alliance tag range (in)", "%.1f", closest.rangeIn);
//            telemetry.addData("Alliance tag bearing (deg)", "%.1f", closest.bearingDeg);
//
//            GoalTagVision.RobotFieldPose visionPose = goalTagVision.getRobotPose(GOAL_TAG_MAX_AGE_MS);
//            if (visionPose != null) {
//                telemetry.addData("Robot pose from tag (Pedro)", "x=%.1f y=%.1f h=%.1f deg",
//                        visionPose.pedroX(), visionPose.pedroY(), visionPose.pedroHeadingDeg());
//                telemetry.addData("Robot pose from tag (Field)", "x=%.1f y=%.1f yaw=%.1f deg",
//                        visionPose.fieldXIn, visionPose.fieldYIn, visionPose.yawDeg);
//                telemetry.addData("Robot pose tag source", "%s (%d%%, age %dms)",
//                        visionPose.label, visionPose.percentVisible, visionPose.ageMs);
//            } else {
//                telemetry.addData("Robot pose from tag", "unavailable (no fresh cluster pose)");
//            }
//        } else {
//            // No tag visible this frame. Leave alliance as-is (or UNKNOWN).
//            telemetry.addData("Alliance detect", "no RED/BLUE tag visible");
//        }
//    }
//
//    /**
//     * Command: keep trying to detect alliance until found or timeout.
//     * Use this before the first shot.
//     */
//    private Command detectAllianceCommand(long timeoutMs) {
//        final long[] startMs = {0};
//        return Command.build()
//                .setStart(() -> {
//                    startMs[0] = System.currentTimeMillis();
//                    // Optional fallback: if you know the side/orientation, set it here when UNKNOWN.
//                    applyAllianceFallbackIfNeeded();
//                })
//                .setExecute(() -> {
//                    detectAllianceFromClosestTag();
//                    // If still unknown, keep trying (or apply fallback logic).
//                    if (detectedAlliance == GoalTagVision.Alliance.UNKNOWN) {
//                        applyAllianceFallbackIfNeeded();
//                    }
//                })
//                .setDone(() -> detectedAlliance != GoalTagVision.Alliance.UNKNOWN
//                        || (System.currentTimeMillis() - startMs[0]) >= timeoutMs)
//                .setEnd(interrupted -> {
//                    // Final fallback hook (user-defined behavior based on situation)
//                    if (detectedAlliance == GoalTagVision.Alliance.UNKNOWN) {
//                        applyAllianceFallbackIfNeeded();
//                    }
//                    telemetry.addData("Alliance final", detectedAllianceName);
//                });
//    }
//
//    /**
//     * Fallback hook for when no alliance tag is seen.
//     * You said logic depends on situation, so this is intentionally a single place
//     * to put that decision.
//     */
//    private void applyAllianceFallbackIfNeeded() {
//        if (detectedAlliance != GoalTagVision.Alliance.UNKNOWN) {
//            return;
//        }
//
//        // TODO: choose your fallback based on the situation.
//        // Examples:
//        // - detectedAlliance = GoalTagVision.Alliance.RED;
//        // - detectedAlliance = GoalTagVision.Alliance.BLUE;
//        // - derive from starting pose / selected auto variant / driver station input
//        // Leave UNKNOWN if you want the robot to keep searching later.
//
//        detectedAllianceName = allianceToName(detectedAlliance);
//    }
//
//    /** Returns true if any currently visible AprilTag belongs to the detected alliance. */
//    private boolean isAllianceTagShowing() {
//        return isAllianceTagShowing(GOAL_TAG_MAX_AGE_MS);
//    }
//
//    private boolean isAllianceTagShowing(long maxAgeMs) {
//        if (goalTagVision == null || !goalTagVision.isAvailable()) {
//            return false;
//        }
//        for (GoalTagVision.GoalTarget target : goalTagVision.getGoalTargets(maxAgeMs)) {
//            if (target == null) continue;
//            if (detectedAlliance == GoalTagVision.Alliance.UNKNOWN || target.alliance == detectedAlliance) {
//                return true;
//            }
//        }
//        return false;
//    }
//
//    /** Best visible target for the detected alliance. */
//    private GoalTagVision.GoalTarget getBestAllianceTarget(boolean requireScorable) {
//        if (goalTagVision == null || !goalTagVision.isAvailable()) {
//            return null;
//        }
//
//        GoalTagVision.GoalTarget best = null;
//        for (GoalTagVision.GoalTarget target : goalTagVision.getGoalTargets(GOAL_TAG_MAX_AGE_MS)) {
//            if (target == null) continue;
//            if (detectedAlliance != GoalTagVision.Alliance.UNKNOWN && target.alliance != detectedAlliance) {
//                continue;
//            }
//            if (requireScorable && !target.isScorable()) {
//                continue;
//            }
//
//            if (best == null
//                    || Math.abs(target.bearingDeg) < Math.abs(best.bearingDeg)
//                    || (Math.abs(target.bearingDeg) == Math.abs(best.bearingDeg)
//                        && target.percentVisible > best.percentVisible)) {
//                best = target;
//            }
//        }
//        return best;
//    }
//
//    /**
//     * Hive tipped check (for your later branch logic).
//     * Suggested use: call after launching 4 balls and waiting briefly.
//     *
//     * Returns true when we can see our alliance's scorable (up-facing) goal tag.
//     * Returns false when no scorable alliance tag is currently visible.
//     */
//    private boolean isAllianceHiveScorableVisible() {
//        return getBestAllianceTarget(true) != null;
//    }
//
//    private static String allianceToName(GoalTagVision.Alliance alliance) {
//        if (alliance == GoalTagVision.Alliance.RED) return "red";
//        if (alliance == GoalTagVision.Alliance.BLUE) return "blue";
//        return "unknown";
//    }
//
//    // ---------------------------------------------------------------------
//    // CASE / PATH HELPERS (fill these in)
//    // ---------------------------------------------------------------------
//
//    /** Example path placeholder: start -> close flower */
//    private Path pathStartToCloseFlower() {
//        // TODO: replace with your real path
//        return Paths.line(startPose, closeFlowerPose).linear(startPose, closeFlowerPose);
//    }
//
//    /** Example path placeholder: start -> garden */
//    private Path pathStartToGarden() {
//        // TODO: replace with your real path
//        return Paths.line(startPose, gardenPose).linear(startPose, gardenPose);
//    }
//
//    /** Example path placeholder: close flower -> close-side shoot pose */
//    private Path pathCloseFlowerToCloseSideShoot() {
//        // TODO: replace with your real path
//        return Paths.line(closeFlowerPose, closeSideShootPose).linear(closeFlowerPose, closeSideShootPose);
//    }
//
//    /** Example path placeholder: garden -> far-side shoot pose */
//    private Path pathGardenToFarSideShoot() {
//        // TODO: replace with your real path
//        return Paths.line(gardenPose, farSideShootPose).linear(gardenPose, farSideShootPose);
//    }
//
//    /**
//     * Named shooting pose selector.
//     * You said "specific named pose that I will input" for opposite-side shooting.
//     * Add/rename cases as needed.
//     */
//    private Pose getNamedShootPose(String name) {
//        if (name == null) return farSideShootPose;
//        switch (name.toLowerCase()) {
//            case "close_side":
//            case "closeside":
//            case "close":
//                return closeSideShootPose;
//            case "far_side":
//            case "farside":
//            case "far":
//                return farSideShootPose;
//            default:
//                // TODO: add more named poses here
//                return farSideShootPose;
//        }
//    }
//
//    /** Opposite-side check helper based on your rule (y > 141.5/2). */
//    private boolean isOppositeSide(Pose pose) {
//        return pose != null && pose.y() > OPPOSITE_SIDE_Y_THRESHOLD;
//    }
//
//    // ---------------------------------------------------------------------
//    // MECHANISM HELPERS
//    // ---------------------------------------------------------------------
//    private void startIntake() {
//        intakeWheel.setPower(-1);
//        leftIntake.setPower(1);
//        rightIntake.setPower(-1);
//        rubber.setPower(RUBBER_POWER);
//    }
//
//    private void stopIntake() {
//        intakeWheel.setPower(0);
//        leftIntake.setPower(0);
//        rightIntake.setPower(0);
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
//                    // Stop shooting actuators at end of shot.
//                    stopFeedGate();
//                    rubber.setPower(0);
//
//                    // Stop flywheel for safety by default; remove this if you want to keep it hot.
//                    FlyWheel.setVelocity(0);
////
////                    telemetry.addData("Shoot/end", interrupted ? "interrupted" : "done");
//                    telemetry.addData("Shoot/aborted", shootAborted);
//                    telemetry.addData("Shoot/ballsLaunched", ballLaunch);
//                });
//    }
//
//    // ---------------------------------------------------------------------
//    // Utility
//    // ---------------------------------------------------------------------
//
//}
//
