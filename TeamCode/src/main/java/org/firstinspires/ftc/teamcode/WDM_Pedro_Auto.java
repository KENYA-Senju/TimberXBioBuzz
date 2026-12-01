package org.firstinspires.ftc.teamcode;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.follower.Follower;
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
    // our poses
    private final Pose start1 = p.of(57, 9, 90);
    private final Pose start2 = p.of(57, 10, 118);
    private final Pose park1 = p.of(10, 96, 118);
    private final Pose park2 = p.of(11, 96, 0);
    // A path starting in front of the up hive, turn toward parking zone, drive to parking zone then park facing into the field.
    private Path turn() {
        return line(start1, start2).linear(start1, start2);
    }
    private Path toPark() {
        return line(start2, park1).linear(start2, park1);
    }
    private Path park() {
        return line(park1, park2).linear(park1, park2); }
    // This sequence puts all three paths together in order.
    private Command autoRoutine() {
        return sequential(
                follow(follower, turn()),
                follow(follower, toPark()),
                follow(follower, park())
        );
    }
        @Override
    public void init() {
        // Initialize the follower and set the starting position.
        Scheduler.reset();
        follower = Constants_New.create(hardwareMap);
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
