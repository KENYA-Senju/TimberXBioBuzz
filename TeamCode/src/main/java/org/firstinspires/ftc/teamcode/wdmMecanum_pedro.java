package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants_New;

@TeleOp(name = "Pedro Mecanum", group = "WDM")
public class wdmMecanum_pedro extends OpMode {
    private DcMotor feedToFlyWheel;
    private DcMotorEx FlyWheel;
    private DcMotor intakeWheel;
    private CRServo leftIntake;
    private CRServo rightIntake;
    private DcMotor rubber;
    private Follower follower;
    double targetFlyWheelVelocity = 1100.0; // A starting flywheel velocity

    double LOCK = 0.5;

    boolean SPIN = false;
    boolean wasRightBumperPressed = false;
    boolean wasDpadRightPressed = false;
    boolean wasDpadLeftPressed = false;
    /**
     * This function is executed when this Op Mode is selected from the Driver Station.
     */
   @Override
    public void init() {
       follower = Constants_New.create(hardwareMap);
        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        rubber = hardwareMap.get(DcMotor.class, "rubber");
        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");
        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        FlyWheel.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        FlyWheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
        intakeWheel.setDirection(DcMotor.Direction.REVERSE);
   }

    private void handleFeedLock() {
        boolean isRightBumperPressed = gamepad1.right_bumper;
        if (isRightBumperPressed && !wasRightBumperPressed) {
            LOCK = -LOCK;
            feedToFlyWheel.setPower(LOCK);
        }
        wasRightBumperPressed = isRightBumperPressed;
    }

    @Override
    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        follower.manual(forward, strafe,turn);
        follower.update();
        handleFeedLock();
        //Setting the flywheel veloicty
        boolean isDpadRightPressed = gamepad1.dpad_right;
        boolean isDpadLeftPressed = gamepad1.dpad_left;

        wasDpadRightPressed = isDpadRightPressed;
        wasDpadLeftPressed = isDpadLeftPressed;
        // Control of intake and shooter - Copied from Author's OBJ
        if (gamepad1.right_trigger_pressed) {
            intakeWheel.setPower(1);
            leftIntake.setPower(1);
            rightIntake.setPower(-1);
            rubber.setPower(0.5);
        } else if (gamepad1.left_trigger_pressed) {
            intakeWheel.setPower(-1);
            leftIntake.setPower(1);
            rightIntake.setPower(-1);
            rubber.setPower(-0.5);
        } else {
            intakeWheel.setPower(0);
            leftIntake.setPower(0);
            rightIntake.setPower(0);
            rubber.setPower(0);
        }
        if (gamepad1.a) {
            if(SPIN) {
                FlyWheel.setVelocity(0);
                SPIN = false;
            }else {
                FlyWheel.setVelocity(targetFlyWheelVelocity);
                SPIN = true;
            }
        }
        if (gamepad1.x) {
            intakeWheel.setPower(-1);
        }
        if (gamepad1.y) {
            rubber.setPower(-0.1);
        }


        if (gamepad1.dpad_up) {
            feedToFlyWheel.setPower(-0.5);
        } else if (gamepad1.dpad_down) {
            feedToFlyWheel.setPower(0.5);
        } else {
            feedToFlyWheel.setPower(LOCK);
        }


        telemetry.addData("OpMode", getClass().getSimpleName());
        telemetry.addData("LOCK", LOCK);
        telemetry.addData("Target Velocity", targetFlyWheelVelocity);
        telemetry.addData("Actual Velocity", FlyWheel.getVelocity());
        telemetry.update();
    }
}