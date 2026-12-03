package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants_New {

    // 1. Drivetrain Motors Configuration
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
    // 2. goBILDA Pinpoint Configuration
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-3.830503028208815);
        c.yPodOffset.set(-7.523971317321298);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    // 3. Foresight Configuration (Baseline defaults for compilation)
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.35841705007495805);
                Controller secondaryTranslationalForward = Controller.proportional(0.1324255229227354);
                Controller primaryTranslationalLateral = Controller.proportional(0.664562487898424);
                Controller secondaryTranslationalLateral = Controller.proportional(0.24553808184174764);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.019165821033821875));
                c.brake.set(Controller.proportionalFeedforward(0.016290947878748595));

                c.headingFeedback.set(Controller.proportional(6.763497992135982));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04285853680103551, 0.007917115325570797));

                c.linearBrakeCoefficients.set(Matrix.diag(0.03774885648577845, 0.052623993349660336));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002640954951794523, 0.0019118211293553847));

                c.maxAchievableForwardVelocity.set(55.381136888429026);
                c.maxAchievableStrafeVelocity.set(40.80243454299314);
                c.naturalForwardDeceleration.set(33.215097392099274);
                c.naturalStrafeDeceleration.set(75.34011935254593);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
