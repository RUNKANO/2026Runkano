package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.follower.Follower;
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

@Autonomous(name = "Red 1 tip", group = "1 tips")
public class Red1Tip extends RobotOpMode {
    Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.75, 7.75, 90);
    private final Pose path1 = poseFactory.of(22.75, 46.75, 90);
    private final Pose point2 = poseFactory.of(14.75, 88.75, 90);
    private Command autoRoutine() {

        return sequential(
                instant(() -> robot.flywheel.setTarget(2260)),
                instant(robot.flywheel::turnOn),
                instant(()->robot.turret.turretToPos(.98)),
                waitMs(2000),
                fire(),
                follow(follower, path1()),
                follow(follower, path2()),
                instant(robot.flywheel::turnOff),
                robot.intake.off()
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

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        Pose robotPose = follower.pose();
        follower.update();
        Scheduler.execute();
        telemetry.addData("X: ", robotPose.x());
        telemetry.addData("Y: ", robotPose.y());
        telemetry.update();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose();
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


