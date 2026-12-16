//package org.firstinspires.ftc.teamcode;
//
//import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
//import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMemberMetadata;
//import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata;
//import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
//
//import java.util.ArrayList;
//
///**
// * BIOBUZZ field geometry used for AprilTag localisation.
// *
// * <p>Coordinate frames:</p>
// * <ul>
// *   <li>SDK field frame: origin at the centre of the 144 in field, +x to the
// *       right, +y forward (towards the blue side), +z up.  This is the frame
// *       that {@code AprilTagDetection.robotPose} is reported in.</li>
// *   <li>Pedro frame: origin at a field corner, same axes, so
// *       {@code pedro = sdkField + 72 in}.</li>
// * </ul>
// *
// * <p>The SDK's built-in BIOBUZZ library puts every cluster at (0,0,0), which
// * makes localisation impossible.  The flat-reference poses below come from the
// * official {@code BIOBUZZ_HiveFlat_Red/Blue.fmap} files (tag centres plus the
// * SDK's member offsets), so they are real field positions in inches.</p>
// *
// * <p>The HIVEs tip about the y axis through {@code (0, 0, pivotHeight)}.  The
// * maps are the untilted (flat) reference, so a vision pose taken from a tipped
// * HIVE has to be rotated back; see {@link GoalTagVision}.</p>
// */
//public final class BioBuzzField {
//
//    /** Half of the 144 in x 144 in field. */
//    public static final double FIELD_HALF_SIZE_IN = 72.0;
//
//    /** Height of the HIVE pivot axis above the tiles. */
//    public static final double HIVE_PIVOT_HEIGHT_IN = 43.95;
//
//    /** Largest HIVE tilt we will solve for. */
//    public static final double MAX_HIVE_TILT_DEG = 35.0;
//
//    /** Tags may be a little noisy; reject poses that are not left level. */
//    public static final double LEVEL_TOLERANCE_DEG = 10.0;
//
//    /** Tag black-edge-to-black-edge size, inches. */
//    public static final double TAG_SIZE_IN = 3.25;
//
//    // Cluster names must match the SDK's because the goal logic keys off them.
//    public static final String RED_SCORING = "RED SCORING";
//    public static final String RED_AUDIENCE = "RED AUDIENCE";
//    public static final String BLUE_AUDIENCE = "BLUE AUDIENCE";
//    public static final String BLUE_SCORING = "BLUE SCORING";
//
//    // Flat-reference cluster origins, field inches (origin = field centre).
//    // Red tags 30-33 / 34-37, blue tags 42-45 / 38-41.
//    private static final double CLUSTER_Z_IN = 35.1356;
//    private static final double RED_Y_IN = -12.736;
//    private static final double BLUE_Y_IN = 12.736;
//    private static final double SCORING_X_IN = -18.22;
//    private static final double AUDIENCE_X_IN = 18.22;
//
//    // Cluster local axes -> field axes for the two cluster orientations.
//    // Scoring faces -x, audience faces +x; both have local +y -> field +y.
//    private static final Quaternion SCORING_ORIENTATION =
//            new Quaternion(0.5f, 0.5f, -0.5f, -0.5f, 0);
//    private static final Quaternion AUDIENCE_ORIENTATION =
//            new Quaternion(0.5f, 0.5f, 0.5f, 0.5f, 0);
//
//    private BioBuzzField() {
//    }
//
//    /**
//     * Builds the corrected BIOBUZZ tag library.  Unlike the SDK library, each
//     * cluster carries its real flat-reference field pose so the pose solver can
//     * produce an absolute robot pose.
//     */
//    public static AprilTagLibrary buildTagLibrary() {
//        AprilTagClusterMetadata redScoring = new AprilTagClusterMetadata(
//                clusterMembers(30),
//                RED_SCORING,
//                RED_SCORING,
//                new VectorF((float) SCORING_X_IN, (float) RED_Y_IN, (float) CLUSTER_Z_IN),
//                DistanceUnit.INCH,
//                SCORING_ORIENTATION);
//
//        AprilTagClusterMetadata redAudience = new AprilTagClusterMetadata(
//                clusterMembers(34),
//                RED_AUDIENCE,
//                RED_AUDIENCE,
//                new VectorF((float) AUDIENCE_X_IN, (float) RED_Y_IN, (float) CLUSTER_Z_IN),
//                DistanceUnit.INCH,
//                AUDIENCE_ORIENTATION);
//
//        AprilTagClusterMetadata blueAudience = new AprilTagClusterMetadata(
//                clusterMembers(38),
//                BLUE_AUDIENCE,
//                BLUE_AUDIENCE,
//                new VectorF((float) AUDIENCE_X_IN, (float) BLUE_Y_IN, (float) CLUSTER_Z_IN),
//                DistanceUnit.INCH,
//                AUDIENCE_ORIENTATION);
//
//        AprilTagClusterMetadata blueScoring = new AprilTagClusterMetadata(
//                clusterMembers(42),
//                BLUE_SCORING,
//                BLUE_SCORING,
//                new VectorF((float) SCORING_X_IN, (float) BLUE_Y_IN, (float) CLUSTER_Z_IN),
//                DistanceUnit.INCH,
//                SCORING_ORIENTATION);
//
//        return new AprilTagLibrary.Builder()
//                .addCluster(redScoring)
//                .addCluster(redAudience)
//                .addCluster(blueAudience)
//                .addCluster(blueScoring)
//                .build();
//    }
//
//    private static ArrayList<AprilTagClusterMemberMetadata> clusterMembers(int firstId) {
//        final float offsetY = 7.1874f;
//        final float offsetZ = -5.622f;
//
//        ArrayList<AprilTagClusterMemberMetadata> members = new ArrayList<>();
//        members.add(new AprilTagClusterMemberMetadata(firstId,
//                new VectorF(-6.50f, offsetY, offsetZ), TAG_SIZE_IN));
//        members.add(new AprilTagClusterMemberMetadata(firstId + 1,
//                new VectorF(-2.75f, offsetY, offsetZ), TAG_SIZE_IN));
//        members.add(new AprilTagClusterMemberMetadata(firstId + 2,
//                new VectorF(2.75f, offsetY, offsetZ), TAG_SIZE_IN));
//        members.add(new AprilTagClusterMemberMetadata(firstId + 3,
//                new VectorF(6.50f, offsetY, offsetZ), TAG_SIZE_IN));
//        return members;
//    }
//
//    /** Converts an SDK field-frame x coordinate to the Pedro frame. */
//    public static double toPedroX(double sdkFieldXIn) {
//        return sdkFieldXIn + FIELD_HALF_SIZE_IN;
//    }
//
//    /** Converts an SDK field-frame y coordinate to the Pedro frame. */
//    public static double toPedroY(double sdkFieldYIn) {
//        return sdkFieldYIn + FIELD_HALF_SIZE_IN;
//    }
//
//    /** Converts an SDK field-frame yaw to a Pedro heading. */
//    public static double toPedroHeading(double sdkYawDeg) {
//        return wrapDegrees(sdkYawDeg + 90.0);
//    }
//
//    public static double wrapDegrees(double degrees) {
//        double wrapped = degrees % 360.0;
//        if (wrapped < 0.0) {
//            wrapped += 360.0;
//        }
//        return wrapped;
//    }
//
//    /** Flat-reference cluster centre in Pedro frame for a known BIOBUZZ cluster name. */
//    public static double[] clusterCenterPedro(String name) {
//        double x;
//        double y;
//        if (RED_SCORING.equals(name)) {
//            x = SCORING_X_IN; y = RED_Y_IN;
//        } else if (RED_AUDIENCE.equals(name)) {
//            x = AUDIENCE_X_IN; y = RED_Y_IN;
//        } else if (BLUE_AUDIENCE.equals(name)) {
//            x = AUDIENCE_X_IN; y = BLUE_Y_IN;
//        } else if (BLUE_SCORING.equals(name)) {
//            x = SCORING_X_IN; y = BLUE_Y_IN;
//        } else {
//            return null;
//        }
//        return new double[] { toPedroX(x), toPedroY(y) };
//    }
//
//    /**
//     * Returns a Pedro-frame aim pose [x, y, headingDeg] that is {@code distanceIn}
//     * away from the named cluster along its outward face normal, facing directly
//     * into the hive (perpendicular to the hive face).
//     */
//    public static double[] clusterPerpendicularAimPosePedro(String name, double distanceIn) {
//        double[] center = clusterCenterPedro(name);
//        if (center == null) {
//            return null;
//        }
//
//        // Scoring clusters face -x (outward normal -x); audience face +x.
//        double normalX;
//        double headingDeg;
//        if (RED_SCORING.equals(name) || BLUE_SCORING.equals(name)) {
//            normalX = -1.0;
//            headingDeg = 0.0; // face +x, toward the hive
//        } else if (RED_AUDIENCE.equals(name) || BLUE_AUDIENCE.equals(name)) {
//            normalX = 1.0;
//            headingDeg = 180.0; // face -x, toward the hive
//        } else {
//            return null;
//        }
//
//        return new double[] { center[0] + normalX * distanceIn, center[1], headingDeg };
//    }
//}
