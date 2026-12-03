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

public class Constants_A {

    // 1. Drivetrain Motors Configuration
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftBack");
        c.backRightName.set("rightBack");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    // 2. goBILDA Pinpoint Configuration
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-3.1405300230491817);
        c.yPodOffset.set(-8.342881090059056);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    // 3. Foresight Configuration (Baseline defaults for compilation)
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.1976461917989688);
                Controller secondaryTranslationalForward = Controller.proportional(0.07302498666620878);
                Controller primaryTranslationalLateral = Controller.proportional(0.25027025503996675);
                Controller secondaryTranslationalLateral = Controller.proportional(0.09246817189289047);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01723541143955638));
                c.brake.set(Controller.proportionalFeedforward(0.014650099723622922));

                c.headingFeedback.set(Controller.proportional(3.0365976680588376));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.049434848669386626, 0.007725025170008905));

                c.linearBrakeCoefficients.set(Matrix.diag(0.036147108374724755, 0.028661975360289773));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002878708880482895, 0.002827396859429038));

                c.maxAchievableForwardVelocity.set(60.19726570581685);
                c.maxAchievableStrafeVelocity.set(49.314205183402045);
                c.naturalForwardDeceleration.set(35.50045010268248);
                c.naturalStrafeDeceleration.set(58.43022343211466);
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
