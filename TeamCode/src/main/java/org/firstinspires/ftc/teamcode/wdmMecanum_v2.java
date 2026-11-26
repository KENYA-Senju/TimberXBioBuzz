package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "WDM Mecanum V2")
public class wdmMecanum_v2 extends LinearOpMode {
    private DcMotor rightBack;
    private DcMotor rightFront;
    private DcMotor leftBack;
    private DcMotor leftFront;
    private DcMotor FlyWheel;
    private DcMotor intakeWheel;
    private CRServo leftIntake;
    private CRServo rightIntake;
    private DcMotor rubber;
    /**
     * This function is executed when this Op Mode is selected from the Driver Station.
     */
    @Override
    public void runOpMode() {
        float forward;
        float strafe;
        float turn;

        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        rubber = hardwareMap.get(DcMotor.class, "rubber");
        FlyWheel = hardwareMap.get(DcMotor.class, "FlyWheel");

        // Reverse the right side.
        rightBack.setDirection(DcMotor.Direction.REVERSE);
        rightFront.setDirection(DcMotor.Direction.REVERSE);
        leftBack.setDirection(DcMotor.Direction.FORWARD);
        leftFront.setDirection(DcMotor.Direction.FORWARD);
        // This makes the robot BRAKE when power becomes zero. The other
        // mode, FLOAT, makes the robot go in neutral and will drift.
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        waitForStart();
        if (opModeIsActive()) {
            // Put run blocks here.
            while (opModeIsActive()) {
                // Simple Mecanum Drive Train
                forward = -gamepad1.left_stick_y;
                strafe = gamepad1.left_stick_x;
                turn = gamepad1.right_stick_x;
                leftFront.setPower(forward + strafe + turn);
                leftBack.setPower(forward - strafe + turn);
                rightFront.setPower(forward - strafe - turn);
                rightBack.setPower(forward + strafe - turn);
                // Control of intake and shooter - Copied from Author's OBJ
                if (gamepad1.right_trigger_pressed) {
                    intakeWheel.setPower(1);
                    leftIntake.setPower(1);
                    rightIntake.setPower(-1);
                    rubber.setPower(-1);
                } else if (gamepad1.left_trigger_pressed) {
                    intakeWheel.setPower(-1);
                    leftIntake.setPower(-1);
                    rightIntake.setPower(1);
                    rubber.setPower(1);
                } else if (gamepad1.a) {
                    FlyWheel.setPower(1);
                } else {
                    intakeWheel.setPower(0);
                    leftIntake.setPower(0);
                    rightIntake.setPower(0);
                    rubber.setPower(0);
                    FlyWheel.setPower(0);
                }
            }
        }
    }
}