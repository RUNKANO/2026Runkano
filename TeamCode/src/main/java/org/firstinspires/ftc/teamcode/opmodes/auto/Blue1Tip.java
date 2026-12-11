package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

@Autonomous(name = "Blue 1 tip", group = "1 tips")
public class Blue1Tip extends RobotOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(86.75, 133.75, -90);
    private final Pose path1 = poseFactory.of(118.75, 94.75, -90);
    private final Pose point2 = poseFactory.of(127.75, 50.75, -90);
    private Command autoRoutine() {

        return sequential(
                instant(() -> robot.flywheel.setTarget(2240)),
                instant(robot.flywheel::turnOn),
                instant(()->robot.turret.turretToPos(.02)),
                waitMs(2000),
                fire(),
                follow(robot.turret.follower, path1()),
                follow(robot.turret.follower, path2()),
                instant(robot.flywheel::turnOff)
        );
    }
    private Command fire() {
        return sequential(
                instant(robot.blocker::unblock),
                robot.intake.fire(),
                waitMs(1000),
                instant(robot.blocker::block),
                robot.intake.on()
        );
    }
    @Override
    public void init() {
        super.init();

        robot.blocker.block();

        robot.turret.follower = Constants.create(hardwareMap);
        robot.turret.follower.setPose(start);
        robot.turret.follower.update();

    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        robot.turret.follower.update();
        Scheduler.execute();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = robot.turret.follower.pose();
        OpModeStorage.red = false;
        //we can add any other end state things to OpModeStorage and then also save them at this point if we need any? Probably will be useful for turret position
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }
}


