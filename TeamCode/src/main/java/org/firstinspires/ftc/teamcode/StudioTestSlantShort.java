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

import org.firstinspires.ftc.teamcode.pedro.Constants_New;

@Autonomous(name = "StudioTestSlantShort", group = "Test")
public class StudioTestSlantShort extends OpMode {
    private Follower follower;

    // external hardware (mirrors StudioAutoSlantFar / other autos)
    private DcMotor feedToFlyWheel;
    private DcMotorEx FlyWheel;
    private DcMotor intakeWheel;
    private CRServo leftIntake;
    private CRServo rightIntake;
    private DcMotor rubber;

    private final PoseFactory p = PoseFactory.degrees();

    // Mirrors StudioAutoSlantShort poses (no launch, just drive start -> park).
    private final Pose start = p.of(31.0969, 11.4217, 56);
    private final Pose park = p.of(5.6357, 100.9314, 0);
//    private final Pose start = p.of(11.4, 31.3, 0);
//    private final Pose park = p.of(100.9, 5.6, 0);

    public Path toPark() {
        return Paths.line(start, park).constant(park);
    }

    private Command autoRoutine() {
        return sequential(
                follow(follower, toPark()),
                instant(this::stopMechanisms)
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants_New.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // Initialize all external hardware (mirrors other autos).
        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
        intakeWheel.setDirection(DcMotor.Direction.REVERSE);
        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        rubber = hardwareMap.get(DcMotor.class, "rubber");

        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");
        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        FlyWheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FlyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("Start", start);
        telemetry.addData("Target", park);
        telemetry.update();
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
