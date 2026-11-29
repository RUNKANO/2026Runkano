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

@Autonomous(name = "Sage 2 Tip", group = "League Meet 2")
public class Sage2Tip extends RobotOpMode {
    Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(134.75, 7.75, 90);
    private final Pose c1 = poseFactory.of(99.75, 22.75, 90);
    private final Pose park = poseFactory.of(132, 30, 90);
    private final Pose parkp1 = poseFactory.of(132, 50, 90);
    private Command autoRoutine() {

        return sequential(
                instant(() -> robot.flywheel.setTarget(2180)),
                instant(robot.flywheel::turnOn),
                instant(()->robot.turret.turretToPos(1-(double)25/250)),
                follow(follower, c1()),
                waitMs(4500),
                fire(),
                robot.intake.off(),
                follow(follower, park()),
                instant(robot.flywheel::turnOff),
                waitMs(4500),
                follow(follower, parkp1())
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

    public Path c1() {
        return Paths.line(start, c1).constant(c1);
    }

    public Path park() {
        return Paths.line(c1, park).constant(park);
    }
    public Path parkp1() {
        return Paths.line(park, parkp1).constant(parkp1);
    }
}

