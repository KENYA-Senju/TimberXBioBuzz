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

import org.firstinspires.ftc.teamcode.pedro.Constants_New;
import org.firstinspires.ftc.teamcode.pedro.Constants_A;

@Autonomous
public class WDM_Pedro_Auto_v2 extends OpMode {
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();
    // our poses
    private final Pose start1 = p.of(57, 9, 90);
    private final Pose start2 = p.of(67, 9, 90);
    private final Pose park1 = p.of(10, 96, 118);
    private final Pose park2 = p.of(11, 96, 0);

    private final Pose start = p.of(57, 9, -90);

    private final Pose path1 = p.of(37.9466, 14.2871, 90);
    private final Pose point2Start = p.of(37.9466, 14.2871, 90);
    private final Pose point2 = p.of(7.1318, 15.2288, -90);
    private final Pose point3 = p.of(7.4447, 9.8988, -90);
    private final Pose point4Start = p.of(7.4447, 9.8988, -90);
    private final Pose point4 = p.of(57.1005, 12.3611, 90);

    public Path path1() {
        return line(start, path1).constant(path1);
    }

    public Path path2() {
        return line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return line(point2, point3).constant(point3);
    }

    public Path path4() {
        return line(point4Start, point4).linear(point4Start, point4);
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
                follow(follower, path3()),
                follow(follower, path4())
        );
    }
        @Override
    public void init() {
        // Initialize the follower and set the starting position.
        Scheduler.reset();
        follower = Constants_A.create(hardwareMap);
        follower.setPose(start1);
        follower.update();
    }
// The start routine runs once.
    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
    }
}
