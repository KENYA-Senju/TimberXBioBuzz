//package org.firstinspires.ftc.teamcode;
//
//import com.pedropathing.follower.Follower;
//import com.pedropathing.ivy.Scheduler;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.CRServo;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.hardware.PIDFCoefficients;
//import com.qualcomm.robotcore.hardware.Servo;
//
//import org.firstinspires.ftc.teamcode.pedro.Constants_New;
//
//@TeleOp(name = "StudioFlowerIntakeTest", group = "Test")
//public class StudioFlowerIntakeTest extends OpMode {
//    private static final String CAMERA_NAME = "webcam 1";
//
//    // ---- Hardware (all initialized) ----
//    private Follower follower;
//    private GoalTagVision vision;
//
//    private DcMotor feedToFlyWheel;
//    private DcMotorEx FlyWheel;
//    private DcMotor intakeWheel;
//    private CRServo leftIntake;
//    private CRServo rightIntake;
//    private DcMotor rubber;
//    private Servo flowerIntake;
//
//    // Flywheel PIDF (same as TeleOp, initialized for completeness)
//    private static final double FLYWHEEL_P = 180.000;
//    private static final double FLYWHEEL_F = 18.1579;
//    private static final double FLYWHEEL_VELOCITY = 1020.0;
//
//    // ---- Flower intake test state ----
//    private double flowerPosition = 0.0;
//    private boolean wasDpadUpPressed = false;
//    private boolean wasDpadDownPressed = false;
//    private boolean wasDpadLeftPressed = false;
//    private boolean wasDpadRightPressed = false;
//    private boolean wasAPressed = false;
//    private boolean wasBPressed = false;
//    private boolean wasXPressed = false;
//    private boolean wasYPressed = false;
//
//    @Override
//    public void init() {
//        Scheduler.reset();
//        follower = Constants_New.create(hardwareMap);
//        follower.setPose(OpModeStorage.autonomousEndPose);
//
//        vision = new GoalTagVision(hardwareMap, CAMERA_NAME);
//
//        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
//        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
//        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
//        rubber = hardwareMap.get(DcMotor.class, "rubber");
//        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");
//        flowerIntake = hardwareMap.get(Servo.class, "flowerIntake");
//        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
//
//        intakeWheel.setDirection(DcMotor.Direction.REVERSE);
//
//        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
//        FlyWheel.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
//        FlyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        FlyWheel.setDirection(DcMotorSimple.Direction.FORWARD);
//        FlyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
//                new PIDFCoefficients(FLYWHEEL_P, 0, 0, FLYWHEEL_F));
//
//        // Initialize all mechanisms to a safe stopped state.
//        intakeWheel.setPower(0);
//        rubber.setPower(0);
//        leftIntake.setPower(0);
//        rightIntake.setPower(0);
//        feedToFlyWheel.setPower(0);
//        FlyWheel.setVelocity(0);
//
//        // Start flower intake at a known position.
//        flowerPosition = clamp(flowerPosition, 0.0, 1.0);
//        flowerIntake.setPosition(flowerPosition);
//
//        telemetry.addLine("StudioFlowerIntakeTest initialized");
//        telemetry.addLine("Only flowerIntake is controlled in this OpMode.");
//        telemetry.update();
//    }
//
//    @Override
//    public void init_loop() {
//        telemetry.addLine("Ready: StudioFlowerIntakeTest");
//        telemetry.addData("Vision", vision == null ? "not initialized" : (vision.isAvailable() ? CAMERA_NAME : "unavailable"));
//        telemetry.addData("Flower position (commanded)", "%.3f", flowerPosition);
//        telemetry.addLine("Controls (loop): DPad Up/Down +/-0.01, DPad Right/Left +/-0.05, A=0.0, B=1.0, X=0.8, Y=0.5");
//        telemetry.update();
//    }
//
//    @Override
//    public void loop() {
//        // Keep non-flower systems initialized but idle/safe. No controls for them.
//        intakeWheel.setPower(0);
//        rubber.setPower(0);
//        leftIntake.setPower(0);
//        rightIntake.setPower(0);
//        feedToFlyWheel.setPower(0);
//        FlyWheel.setVelocity(0);
//        follower.update();
//
//        handleFlowerIntakeControls();
//        flowerIntake.setPosition(flowerPosition);
//
//        telemetry.addLine("=== FLOWER INTAKE TEST (only control) ===");
//        telemetry.addData("Commanded position", "%.3f", flowerPosition);
//        telemetry.addData("Servo reported position", "%.3f", flowerIntake.getPosition());
//        telemetry.addLine();
//        telemetry.addLine("Controls:");
//        telemetry.addLine("DPad Up    = +0.01");
//        telemetry.addLine("DPad Down  = -0.01");
//        telemetry.addLine("DPad Right = +0.05");
//        telemetry.addLine("DPad Left  = -0.05");
//        telemetry.addLine("A = 0.00 (min)");
//        telemetry.addLine("B = 1.00 (max)");
//        telemetry.addLine("X = 0.80 (TeleOp open value)");
//        telemetry.addLine("Y = 0.50 (middle)");
//        telemetry.addLine();
//        telemetry.addLine("Other systems initialized but held idle (no controls).");
//        telemetry.update();
//    }
//
//    private void handleFlowerIntakeControls() {
//        boolean dpadUp = gamepad1.dpad_up;
//        boolean dpadDown = gamepad1.dpad_down;
//        boolean dpadLeft = gamepad1.dpad_left;
//        boolean dpadRight = gamepad1.dpad_right;
//        boolean a = gamepad1.a;
//        boolean b = gamepad1.b;
//        boolean x = gamepad1.x;
//        boolean y = gamepad1.y;
//
//        if (dpadUp && !wasDpadUpPressed) {
//            flowerPosition += 0.01;
//        }
//        if (dpadDown && !wasDpadDownPressed) {
//            flowerPosition -= 0.01;
//        }
//        if (dpadRight && !wasDpadRightPressed) {
//            flowerPosition += 0.05;
//        }
//        if (dpadLeft && !wasDpadLeftPressed) {
//            flowerPosition -= 0.05;
//        }
//
//        if (a && !wasAPressed) {
//            flowerPosition = 0.0;
//        }
//        if (b && !wasBPressed) {
//            flowerPosition = 1.0;
//        }
//        if (x && !wasXPressed) {
//            flowerPosition = 0.8;
//        }
//        if (y && !wasYPressed) {
//            flowerPosition = 0.5;
//        }
//
//        flowerPosition = clamp(flowerPosition, 0.0, 1.0);
//
//        wasDpadUpPressed = dpadUp;
//        wasDpadDownPressed = dpadDown;
//        wasDpadLeftPressed = dpadLeft;
//        wasDpadRightPressed = dpadRight;
//        wasAPressed = a;
//        wasBPressed = b;
//        wasXPressed = x;
//        wasYPressed = y;
//    }
//
//    private static double clamp(double value, double min, double max) {
//        return Math.max(min, Math.min(max, value));
//    }
//
//    @Override
//    public void stop() {
//        intakeWheel.setPower(0);
//        rubber.setPower(0);
//        leftIntake.setPower(0);
//        rightIntake.setPower(0);
//        feedToFlyWheel.setPower(0);
//        FlyWheel.setVelocity(0);
//
//        if (vision != null) {
//            vision.close();
//        }
//    }
//}
