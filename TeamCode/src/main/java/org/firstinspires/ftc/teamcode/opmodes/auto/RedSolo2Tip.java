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

@Autonomous(name = "Red solo 2 tip", group = "League Meet 2")
public class RedSolo2Tip extends RobotOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.75, 7.75, 90);
    private final Pose gardP1 = poseFactory.of(15.75, 12.75, -90);
    private final Pose gard = poseFactory.of(9, 9, -90);
    private final Pose cy1p1 = poseFactory.of(35.75, 107.75, -90);
    private final Pose cy1 = poseFactory.of(46.75, 118.75, 90);
    private final Pose ficy2 = poseFactory.of(47, 127, 90);
    private final Pose fi2p1 = poseFactory.of(35.75, 107.75, 90);
    private final Pose fi2 = poseFactory.of(13.75, 45.75, 180);
    private final Pose cy3p1 = poseFactory.of(35.75, 107.75, 180);
    private final Pose cy3 = poseFactory.of(46.75, 118.75, 90);
    private final Pose parkp1 = poseFactory.of(27.75, 88.75, 90);
    private final Pose park = poseFactory.of(16.75, 88.75, 90);
    private Command autoRoutine() {

        return sequential(
                instant(() -> robot.flywheel.setTarget(2240)),
                instant(robot.flywheel::turnOn),
                instant(()->robot.turret.turretToPos((double)180/250)),
                waitMs(700),
                fire(),
                follow(robot.turret.follower, gardP1()),
                follow(robot.turret.follower, gard()),
                waitMs(300),
                instant(()->robot.turret.turretToPos((double)200/250)),
                follow(robot.turret.follower, cy1p1()),
                follow(robot.turret.follower, cy1()),
                robot.flowerIntake.down(),
                fire(),
                follow(robot.turret.follower, ficy2()),
                waitMs(500),
                fire(),
                robot.intake.off(),
                follow(robot.turret.follower, fi2p1()),
                robot.intake.on(),
                follow(robot.turret.follower, fi2()),
                waitMs(1000),
                robot.intake.off(),
                follow(robot.turret.follower, cy3p1()),
                robot.flowerIntake.up(),
                follow(robot.turret.follower, cy3()),
                fire(),
                robot.intake.off(),
                instant(robot.flywheel::turnOff),
                follow(robot.turret.follower, parkp1()),
                follow(robot.turret.follower, park())
        );
    }
    private Command fire() {
        return sequential(
                instant(robot.blocker::unblock),
                robot.intake.fire(),
                waitMs(700),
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
        Pose robotPose = robot.turret.follower.pose();
        robot.turret.follower.update();
        Scheduler.execute();
        telemetry.addData("X: ", robotPose.x());
        telemetry.addData("Y: ", robotPose.y());
        telemetry.update();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = robot.turret.follower.pose();
        OpModeStorage.red = false;
        //we can add any other end state things to OpModeStorage and then also save them at this point if we need any? Probably will be useful for turret position
    }

    public Path gardP1() {
        return Paths.line(start, gardP1).constant(gardP1);
    }

    public Path gard() {
        return Paths.line(gardP1, gard).constant(gard);
    }

    public Path cy1p1() {
        return Paths.line(gard, cy1p1).constant(cy1p1);
    }

    public Path cy1() {
        return Paths.line(cy1p1, cy1).constant(cy1);
    }

    public Path ficy2() {
        return Paths.line(cy1, ficy2).constant(ficy2);
    }

    public Path fi2p1() {
        return Paths.line(ficy2, fi2p1).constant(fi2p1);
    }

    public Path fi2() {
        return Paths.line(fi2p1, fi2).constant(fi2);
    }

    public Path cy3p1() {
        return Paths.line(fi2, cy3p1).constant(cy3p1);
    }

    public Path cy3() {
        return Paths.line(cy3p1, cy3).constant(cy3);
    }

    public Path parkp1() {
        return Paths.line(cy3, parkp1).constant(parkp1);
    }

    public Path park() {
        return Paths.line(parkp1, park).constant(park);
    }
}

