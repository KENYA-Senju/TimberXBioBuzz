package org.firstinspires.ftc.teamcode;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.pedropathing.follower.Follower;
import com.pedropathing.api.Paths;
import org.firstinspires.ftc.teamcode.pedro.Constants_New;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
@Autonomous(name = "Pedro_Auto", group = "WDM")
public class WDM_Pedro_Auto extends OpMode {
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    // Mechanisms that run for the whole autonomous routine.
    private DcMotor intakeWheel;
    private DcMotorEx FlyWheel;
    private DcMotor rubber;
    private static final double INTAKE_WHEEL_POWER = 1.0;
    private static final double RUBBER_POWER = 1.0;
    private static final double TARGET_FLYWHEEL_VELOCITY = 1500.0;
    // our poses
    private final Pose start1 = p.of(57, 9, 90);
    private final Pose start2 = p.of(57, 10, 118);
    private final Pose park1 = p.of(10, 96, 118);
    private final Pose park2 = p.of(11, 96, 0);

    private final Pose path1Control1 = p.of(34.3622, 46.9989, 0);
    private final Pose point2 = p.of(56.0314, 7.7044, -174.2758);

    // A path starting in front of the up hive, turn toward parking zone, drive to parking zone then park facing into the field.
    private Path turn() {
        return line(start1, start2).linear(start1, start2);
    }
    private Path toPark() {
        return line(start2, park1).linear(start2, park1);
    }

    public Path path1() {
        return Paths.curve(start1, path1Control1, point2).linear(start1, point2);
    }

    public Path path2() {
        return Paths.line(point2, park1).reverseTangent();
    }
    private Path park() {
        return line(park1, park2).linear(park1, park2); }
    // This sequence puts all three paths together in order.
    private Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2())
                /*follow(follower, park())*/
        );
    }
    @Override
    public void init() {
        // Initialize the follower and set the starting position.
        Scheduler.reset();
        follower = Constants_New.create(hardwareMap);
        follower.setPose(start1);
        follower.update();
        // Initialize mechanisms; they are started in start() and run the whole routine.
        intakeWheel = hardwareMap.get(DcMotor.class, "intakeWheel");
        intakeWheel.setDirection(DcMotor.Direction.REVERSE);
        rubber = hardwareMap.get(DcMotor.class, "rubber");
        FlyWheel = hardwareMap.get(DcMotorEx.class, "FlyWheel");
        FlyWheel.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        FlyWheel.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        FlyWheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }
// The start routine runs once.
    @Override
    public void start() {
        schedule(autoRoutine());
        startMechanisms();
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        // Keep intakeWheel, FlyWheel, and rubber running for the whole routine.
        startMechanisms();
    }

    @Override
    public void stop() {
        // Stop mechanisms when the routine ends.
        intakeWheel.setPower(0);
        rubber.setPower(0);
        FlyWheel.setVelocity(0);
    }

    private void startMechanisms() {
        intakeWheel.setPower(INTAKE_WHEEL_POWER);
        rubber.setPower(RUBBER_POWER);
        FlyWheel.setVelocity(TARGET_FLYWHEEL_VELOCITY);
    }
}
