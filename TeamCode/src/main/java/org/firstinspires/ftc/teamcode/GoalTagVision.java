//package org.firstinspires.ftc.teamcode;
//
//import android.util.Size;
//
//import com.qualcomm.robotcore.hardware.HardwareMap;
//
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
//import org.firstinspires.ftc.robotcore.external.navigation.Position;
//import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
//import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
//import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
//import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//
//import java.util.ArrayList;
//import java.util.Collections;
//import java.util.List;
//
///**
// * Reads the BIOBUZZ HIVE AprilTag clusters from a webcam and, because the HIVEs
// * are the only field tags, turns those clusters into an absolute robot pose.
// *
// * <p>Each HIVE has two CELLs.  The cluster on the upward-facing CELL is the
// * scorable goal; the cluster on the downward-facing CELL is not.  The SDK's
// * cluster pose points at the centre of the CELL opening, so ftcPose range and
// * bearing already target the opening rather than the sticker.</p>
// *
// * <p>The official flat-reference maps assume the HIVE is level.  In the real
// * field the HIVE tips about the y axis through {@code (0,0,43.95)}.  A pose
// * solved against the level map is therefore rotated by {@code -tilt} about that
// * axis.  The solver below recovers the tilt from the fact that the robot is on
// * the floor ({@code z = 0}) and undoes it, including the heading.</p>
// */
//public final class GoalTagVision {
//
//    /**
//     * Camera position in the FTC robot frame: +x right, +y forward, +z up.
//     * The camera is 6 in left, 4 in forward, and 8.5 in up from the robot
//     * origin, pointing forward and level.
//     */
//    private static final Position CAMERA_POSITION =
//            new Position(DistanceUnit.INCH, 3, 5.5, 8, 0);
//
//    /**
//     * Offset yaw 0 / pitch -90 / roll 0 is the SDK's "camera points straight
//     * ahead" convention.  This camera is mounted facing forward and tilted up
//     * 45 degrees, so pitch is -90 + 45 = -45.
//     */
//    private static final YawPitchRollAngles CAMERA_ORIENTATION =
//            new YawPitchRollAngles(AngleUnit.DEGREES, 0.0, -58.6, 0.0, 0);
//
//    private static final double HIVE_PIVOT_HEIGHT_IN = BioBuzzField.HIVE_PIVOT_HEIGHT_IN;
//    private static final double MAX_HIVE_TILT_RAD =
//            Math.toRadians(BioBuzzField.MAX_HIVE_TILT_DEG);
//    private static final double LEVEL_TOLERANCE_RAD =
//            Math.toRadians(BioBuzzField.LEVEL_TOLERANCE_DEG);
//
//    public enum Alliance {
//        RED,
//        BLUE,
//        UNKNOWN
//    }
//
//    /** One visible BIOBUZZ HIVE cell AprilTag cluster. */
//    public static final class GoalTarget {
//        public final Alliance alliance;
//        public final String label;
//        public final double rangeIn;
//        public final double bearingDeg;
//        public final double xRightIn;
//        public final double yForwardIn;
//        public final double rollDeg;
//        public final long ageMs;
//        public final int percentVisible;
//
//        private GoalTarget(Alliance alliance, String label, double rangeIn, double bearingDeg,
//                           double xRightIn, double yForwardIn,
//                           double rollDeg, long ageMs, int percentVisible) {
//            this.alliance = alliance;
//            this.label = label;
//            this.rangeIn = rangeIn;
//            this.bearingDeg = bearingDeg;
//            this.xRightIn = xRightIn;
//            this.yForwardIn = yForwardIn;
//            this.rollDeg = rollDeg;
//            this.ageMs = ageMs;
//            this.percentVisible = percentVisible;
//        }
//
//        public boolean isRed() {
//            return alliance == Alliance.RED;
//        }
//
//        public boolean isBlue() {
//            return alliance == Alliance.BLUE;
//        }
//
//        /**
//         * True when the cluster is right-side up, meaning the CELL it is
//         * mounted on is facing upward and can accept scoring elements.
//         */
//        public boolean isScorable() {
//            return Math.abs(rollDeg) < 90.0;
//        }
//    }
//
//    /**
//     * Absolute robot pose in the SDK field frame, already corrected for HIVE
//     * tilt.  Convert to Pedro coordinates with {@link
//     */
//    public static final class RobotFieldPose {
//        /** Field-centre x, inches. */
//        public final double fieldXIn;
//        /** Field-centre y, inches. */
//        public final double fieldYIn;
//        /** SDK field yaw, degrees. */
//        public final double yawDeg;
//        /** Estimated HIVE tip angle (positive = -y side up), degrees. */
//        public final double hiveTiltDeg;
//        public final long ageMs;
//        public final String label;
//        public final int percentVisible;
//        /** Residual pitch/roll after flattening, degrees.  Lower is better. */
//        public final double levelErrorDeg;
//
//        private RobotFieldPose(double fieldXIn, double fieldYIn, double yawDeg,
//                               double hiveTiltDeg, long ageMs, String label,
//                               int percentVisible, double levelErrorDeg) {
//            this.fieldXIn = fieldXIn;
//            this.fieldYIn = fieldYIn;
//            this.yawDeg = yawDeg;
//            this.hiveTiltDeg = hiveTiltDeg;
//            this.ageMs = ageMs;
//            this.label = label;
//            this.percentVisible = percentVisible;
//            this.levelErrorDeg = levelErrorDeg;
//        }
//
//        public double pedroX() {
//            return BioBuzzField.toPedroX(fieldXIn);
//        }
//
//        public double pedroY() {
//            return BioBuzzField.toPedroY(fieldYIn);
//        }
//
//        public double pedroHeadingDeg() {
//            return BioBuzzField.toPedroHeading(yawDeg);
//        }
//    }
//
//    private final AprilTagProcessor processor;
//    private final VisionPortal portal;
//    private final String error;
//
//    public GoalTagVision(HardwareMap hardwareMap, String cameraName) {
//        AprilTagProcessor builtProcessor = null;
//        VisionPortal builtPortal = null;
//        String buildError = null;
//
//        try {
//            builtProcessor = new AprilTagProcessor.Builder()
//                    .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
//                    .setTagLibrary(BioBuzzField.buildTagLibrary())
//                    .setCameraPose(CAMERA_POSITION, CAMERA_ORIENTATION)
//                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
//                    .setDrawTagOutline(true)
//                    .setDrawTagID(true)
//                    .setLensIntrinsics(630.3342457176087,630.5002842071603, 314.84183949466683, 260.30722299832223)
//                    .build();
//
//            builtPortal = new VisionPortal.Builder()
//                    .setCamera(hardwareMap.get(WebcamName.class, cameraName))
//                    .setCameraResolution(new Size(640, 480))
//                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
//                    .addProcessor(builtProcessor)
//                    .build();
//        } catch (RuntimeException e) {
//            // A missing or busy camera must not take the whole TeleOp down.
//            buildError = e.getClass().getSimpleName() + ": " + e.getMessage();
//            if (builtPortal != null) {
//                builtPortal.close();
//                builtPortal = null;
//            }
//            builtProcessor = null;
//        }
//
//        processor = builtProcessor;
//        portal = builtPortal;
//        error = buildError;
//    }
//
//    public boolean isAvailable() {
//        return processor != null && portal != null;
//    }
//
//    public String getError() {
//        return error;
//    }
//
//    /**
//     * Returns {@code true} when the freshest visible HIVE pose indicates the hive
//     * is tipped beyond the normal level tolerance, {@code false} when a fresh pose
//     * is visible but level, or {@code null} when no usable HIVE pose is available.
//     */
//    public Boolean getHiveTipped(long maxAgeMs) {
//        RobotFieldPose pose = getRobotPose(maxAgeMs);
//        if (pose == null) {
//            return null;
//        }
//        return Math.abs(pose.hiveTiltDeg) >= BioBuzzField.LEVEL_TOLERANCE_DEG;
//    }
//
//    /**
//     * Returns the best absolute robot pose from the freshest, most complete HIVE
//     * cluster, or {@code null} if no usable cluster is in view.  A pose is only
//     * accepted when the tilt solution passes the level-robot pitch check.
//     */
//    public RobotFieldPose getRobotPose(long maxAgeMs) {
//        if (!isAvailable()) {
//            return null;
//        }
//
//        long now = System.nanoTime();
//        long maxAgeNs = maxAgeMs * 1_000_000L;
//        RobotFieldPose best = null;
//
//        for (AprilTagDetection detection : processor.getDetections()) {
//            if (!(detection instanceof AprilTagClusterDetection)) {
//                continue;
//            }
//
//            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
//            if (cluster.robotPose == null || cluster.metadata == null) {
//                continue;
//            }
//
//            long ageNs = now - cluster.frameAcquisitionNanoTime;
//            if (ageNs < 0 || ageNs > maxAgeNs) {
//                continue;
//            }
//
//            RobotFieldPose pose = solveRobotPose(cluster, ageNs);
//            if (pose == null) {
//                continue;
//            }
//
//            if (best == null
//                    || pose.percentVisible > best.percentVisible
//                    || (pose.percentVisible == best.percentVisible
//                        && pose.levelErrorDeg < best.levelErrorDeg)) {
//                best = pose;
//            }
//        }
//
//        return best;
//    }
//
//    private static RobotFieldPose solveRobotPose(AprilTagClusterDetection cluster, long ageNs) {
//        Pose3D robotPose = cluster.robotPose;
//        Position position = robotPose.getPosition().toUnit(DistanceUnit.INCH);
//        YawPitchRollAngles orientation = robotPose.getOrientation();
//
//        double rawX = position.x;
//        double rawY = position.y;
//        double rawZ = position.z;
//        double rawYaw = Math.toRadians(orientation.getYaw(AngleUnit.DEGREES));
//        double rawPitch = Math.toRadians(orientation.getPitch(AngleUnit.DEGREES));
//        double rawRoll = Math.toRadians(orientation.getRoll(AngleUnit.DEGREES));
//
//        // The SDK reports the pose solved against the level reference map.  A
//        // tipped HIVE therefore shows up as a false pose.  Rebuild its rotation
//        // with the SDK's own intrinsic ZXY order so we can rotate it back.
//        double[][] rawRotation = rotationFromYpr(rawYaw, rawPitch, rawRoll);
//
//        // There are two ground-touching tilt solutions.  Both put the robot's
//        // height at zero, but only the correct one also flattens the robot's
//        // orientation (its pitch and roll must both go to zero).  Pick the one
//        // that leaves the robot level.
//        double bestLevelError = Double.POSITIVE_INFINITY;
//        double correctPhi = Double.NaN;
//        double correctedX = Double.NaN;
//        double correctedY = rawY;
//        double correctedYawRad = Double.NaN;
//
//        for (double phi : candidatePhis(
//                rawX, rawZ - HIVE_PIVOT_HEIGHT_IN, -HIVE_PIVOT_HEIGHT_IN)) {
//            double cosPhi = Math.cos(phi);
//            double sinPhi = Math.sin(phi);
//
//            // Undo the tilt about the y axis through the pivot.
//            double candidateX = rawX * cosPhi - rawZ * sinPhi
//                    + HIVE_PIVOT_HEIGHT_IN * sinPhi;
//            double[][] candidateRotation = rotateAboutY(rawRotation, -phi);
//
//            double heading = Math.atan2(candidateRotation[1][0], candidateRotation[0][0]);
//            double residualPitch = Math.asin(clamp(candidateRotation[2][1], -1.0, 1.0));
//            double residualRoll = Math.atan2(
//                    -candidateRotation[2][0], candidateRotation[2][2]);
//            double levelError = Math.max(Math.abs(residualPitch), Math.abs(residualRoll));
//
//            if (levelError < bestLevelError) {
//                bestLevelError = levelError;
//                correctPhi = phi;
//                correctedX = candidateX;
//                correctedY = rawY;
//                correctedYawRad = heading;
//            }
//        }
//
//        // No solution at all, or the best solution still leaves the robot
//        // visibly tilted: the frame is degenerate or the tags disagree.
//        if (Double.isNaN(correctPhi) || bestLevelError > LEVEL_TOLERANCE_RAD) {
//            return null;
//        }
//
//        String label = cluster.metadata.name == null ? "" : cluster.metadata.name;
//
//        return new RobotFieldPose(
//                correctedX,
//                correctedY,
//                BioBuzzField.wrapDegrees(Math.toDegrees(correctedYawRad)),
//                Math.toDegrees(-correctPhi),
//                ageNs / 1_000_000L,
//                label,
//                cluster.percentClusterFound,
//                Math.toDegrees(bestLevelError));
//    }
//
//    /**
//     * Rotation matrix from SDK {@link YawPitchRollAngles}.  The SDK reports the
//     * robot pose as intrinsic ZXY, which is the same matrix as extrinsic
//     * YXZ(roll, pitch, yaw).  This mirrors {@code Orientation.getRotationMatrix}.
//     */
//    private static double[][] rotationFromYpr(double yaw, double pitch, double roll) {
//        double cf = Math.cos(roll);
//        double sf = Math.sin(roll);
//        double cs = Math.cos(pitch);
//        double ss = Math.sin(pitch);
//        double ct = Math.cos(yaw);
//        double st = Math.sin(yaw);
//
//        return new double[][]{
//                {cf * ct - sf * ss * st, -cs * st, ct * sf + cf * ss * st},
//                {cf * st + ct * sf * ss, cs * ct, sf * st - cf * ct * ss},
//                {-cs * sf, ss, cf * cs}
//        };
//    }
//
//    /** Returns {@code Ry(angle) * rotation}, rotating about the field y axis. */
//    private static double[][] rotateAboutY(double[][] rotation, double angle) {
//        double c = Math.cos(angle);
//        double s = Math.sin(angle);
//
//        double[][] result = new double[3][3];
//        for (int column = 0; column < 3; column++) {
//            result[0][column] = c * rotation[0][column] + s * rotation[2][column];
//            result[1][column] = rotation[1][column];
//            result[2][column] = -s * rotation[0][column] + c * rotation[2][column];
//        }
//        return result;
//    }
//
//    private static double[] candidatePhis(double a, double b, double c) {
//        double radius = Math.hypot(a, b);
//        if (radius < 1e-9 || Math.abs(c) > radius) {
//            return new double[0];
//        }
//
//        double alpha = Math.asin(clamp(c / radius, -1.0, 1.0));
//        double base = Math.atan2(b, a);
//        double phi1 = normalizeAngle(alpha - base);
//        double phi2 = normalizeAngle(Math.PI - alpha - base);
//
//        boolean in1 = Math.abs(phi1) <= MAX_HIVE_TILT_RAD;
//        boolean in2 = Math.abs(phi2) <= MAX_HIVE_TILT_RAD;
//        if (in1 && in2) {
//            return new double[]{phi1, phi2};
//        }
//        if (in1) {
//            return new double[]{phi1};
//        }
//        if (in2) {
//            return new double[]{phi2};
//        }
//        return new double[0];
//    }
//
//    private static double normalizeAngle(double radians) {
//        double wrapped = (radians + Math.PI) % (2.0 * Math.PI);
//        if (wrapped < 0.0) {
//            wrapped += 2.0 * Math.PI;
//        }
//        return wrapped - Math.PI;
//    }
//
//    private static double clamp(double value, double min, double max) {
//        return Math.max(min, Math.min(max, value));
//    }
//
//    /**
//     * Returns the scorable (upward-facing CELL) cluster the robot is aimed at
//     * most closely, or {@code null} if the camera is unavailable or no fresh
//     * scorable goal is in view.  The closest-to-centre cluster wins, with tag
//     * visibility as a tie-breaker.
//     */
//    public GoalTarget getBestGoalTarget(long maxAgeMs) {
//        if (!isAvailable()) {
//            return null;
//        }
//
//        GoalTarget best = null;
//
//        for (GoalTarget candidate : getGoalTargets(maxAgeMs)) {
//            if (!candidate.isScorable()) {
//                continue;
//            }
//
//            if (best == null) {
//                best = candidate;
//                continue;
//            }
//
//            double candidateAim = Math.abs(candidate.bearingDeg);
//            double bestAim = Math.abs(best.bearingDeg);
//
//            if (candidateAim < bestAim
//                    || (candidateAim == bestAim
//                        && candidate.percentVisible > best.percentVisible)) {
//                best = candidate;
//            }
//        }
//
//        return best;
//    }
//
//    /**
//     * Returns every fresh BIOBUZZ cluster currently visible, including the
//     * upside-down (non-scorable) ones.  Useful for telemetry and debugging.
//     */
//    public List<GoalTarget> getGoalTargets(long maxAgeMs) {
//        if (!isAvailable()) {
//            return Collections.emptyList();
//        }
//
//        long now = System.nanoTime();
//        long maxAgeNs = maxAgeMs * 1_000_000L;
//        List<GoalTarget> targets = new ArrayList<>();
//
//        for (AprilTagDetection detection : processor.getDetections()) {
//            // BIOBUZZ only defines clusters; singles are not valid goals.
//            if (!(detection instanceof AprilTagClusterDetection)) {
//                continue;
//            }
//
//            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
//
//            if (cluster.ftcPose == null || cluster.metadata == null) {
//                continue;
//            }
//
//            long ageNs = now - cluster.frameAcquisitionNanoTime;
//            if (ageNs < 0 || ageNs > maxAgeNs) {
//                continue;
//            }
//
//            String name = cluster.metadata.name == null ? "" : cluster.metadata.name;
//
//            Alliance alliance = Alliance.UNKNOWN;
//            if (name.startsWith("RED")) {
//                alliance = Alliance.RED;
//            } else if (name.startsWith("BLUE")) {
//                alliance = Alliance.BLUE;
//            } else {
//                continue;
//            }
//
//            targets.add(new GoalTarget(
//                    alliance,
//                    name,
//                    cluster.ftcPose.range,
//                    cluster.ftcPose.bearing,
//                    cluster.ftcPose.x,
//                    cluster.ftcPose.y,
//                    cluster.ftcPose.roll,
//                    ageNs / 1_000_000L,
//                    cluster.percentClusterFound));
//        }
//
//        return targets;
//    }
//
//    public void close() {
//        if (portal != null) {
//            portal.close();
//        }
//    }
//}
