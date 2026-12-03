package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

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
import org.firstinspires.ftc.teamcode.pedro.Constants_A;

@Autonomous
public class WDM_Pedro_Auto extends OpMode {
    private Follower follower;
    // external hardware (mirrors wdmMecanum_pedro)
    private DcMotor feedToFlyWheel;
    private DcMotorEx FlyWheel;
    private DcMotor intakeWheel;
    private CRServo leftIntake;
    private CRServo rightIntake;
    private DcMotor rubber;
    // hardware power / velocity held for the whole autonomous
    private static final double INTAKE_POWER = 1.0;
    private static final double RUBBER_POWER = 1.0;
    private static final double FLYWHEEL_VELOCITY = 1400.0;
    private final PoseFactory p = PoseFactory.degrees();
    // our poses
    private final Pose start1 = p.of(57, 9, 90);
    private final Pose start2 = p.of(67, 9, 90);
    private final Pose park1 = p.of(10, 96, 118);
    private final Pose park2 = p.of(11, 96, 0);

    private final Pose start = p.of(57, 9, 90);

    private final Pose path1 = p.of(9.3275, 15.2288, -90);
    private final Pose path1Control1 = p.of(26.2532, 21.4746, 0);

    private final Pose path2 = p.of(9.3275, 10.00, -90);

    private final Pose point3Start = p.of(9.2826, 9.0618, -90);
    private final Pose point3 = p.of(56.8793, 11.4888, 90);
    private final Pose point3Control1 = p.of(33.5261, 20.5873, 0);

    public Path path1() {
        return curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2(){
        return line(path1, path2).constant(path2);
    }
    public Path path3() {
        return curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    // A path starting in front of the up hive, turn toward parking zone, drive to parking zone then park facing into the field.
    private Path turn() {
        return line(start1, start2).linear(start1, start2);
    }
    private Path toPark() {
        return line(start2, park1).linear(start2, park1);
    }
    private Path park() {return line(park1, park2).linear(park1, park2); }


    // This sequence puts all three paths together in order.
    private Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3())
                );
    }
    @Override
    public void init() {
        // Initialize the follower and set the starting position.
        Scheduler.reset();
        follower = Constants_New.create(hardwareMap);
        follower.setPose(start1);
        follower.update();
        // Initialize all external hardware (mirrors wdmMecanum_pedro).
        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
        intakeWheel.setDirection(DcMotor.Direction.REVERSE);
        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
        rightIntake = hardwareMap.get(CRServo.class, "rightIntake");
        rubber = hardwareMap.get(DcMotor.class, "rubber");
        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");
        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        FlyWheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FlyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Initialize feedToFlyWheel, but do not give it power.
        feedToFlyWheel = hardwareMap.get(DcMotor.class, "Two");
    }
    // The start routine runs once.
    @Override
    public void start() {
        schedule(autoRoutine());
        // Run hardware for the entire autonomous, until all paths are completed.
        startMechanisms();
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        if (!follower.isBusy()) {
            telemetry.addLine("Path Schedule Complete");
            // All paths are complete; stop all hardware.
            stopMechanisms();
        }
    }

    // Power intake/rubber and servos, and spin up the flywheel, for the whole routine.
    private void startMechanisms() {
        intakeWheel.setPower(INTAKE_POWER);
        rubber.setPower(RUBBER_POWER);
        leftIntake.setPower(1);
        rightIntake.setPower(-1);
        FlyWheel.setVelocity(FLYWHEEL_VELOCITY);
    }

    // Stop all hardware once all paths are completed.
    private void stopMechanisms() {
        intakeWheel.setPower(0);
        rubber.setPower(0);
        leftIntake.setPower(0);
        rightIntake.setPower(0);
        FlyWheel.setVelocity(0);
        feedToFlyWheel.setPower(0);
    }
}
