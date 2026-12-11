package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

@Autonomous(name = "Blue solo 2 tip", group = "League Meet 2")
public class BlueSolo2Tip extends RobotOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();




    private final Pose start = poseFactory.of(86.75, 133.75, 90);
    private final Pose gardP1 = poseFactory.of(122.75, 127.75, -270);
    private final Pose gard = poseFactory.of(133, 133, -270);
    private final Pose cy1p1 = poseFactory.of(104.75, 28.75, -270);
    private final Pose cy1 = poseFactory.of(94.75, 22.75, -90);
    private final Pose ficy2 = poseFactory.of(94.75, 12.5, -90);
    private final Pose fi1R = poseFactory.of(94.75,25,-90);
    private final Pose fi1R2 = poseFactory.of(94.75,12.5,-90);
    private final Pose fi2p1 = poseFactory.of(94.75, 20, -90);
    private final Pose fi2 = poseFactory.of(127, 94, 0);
    private final Pose fi2p1control1 = poseFactory.of(130, 22, 0);
    private final Pose fi2p1control2 = poseFactory.of(104, 94.75, 0);
    private final Pose fi2R = poseFactory.of(120,94,0);
    private final Pose fi2R2 = poseFactory.of(129,94,0);
    private final Pose cy3p1 = poseFactory.of(104.75, 28.75, 0);
    private final Pose cy3 = poseFactory.of(94.75, 22.75, -90);
    private final Pose parkp1 = poseFactory.of(115.75, 51.75, -90);
    private final Pose park = poseFactory.of(126.75, 51.75, -90);
    private Command autoRoutine() {

        return sequential(
                instant(() -> robot.flywheel.setTarget(2240)),
                instant(robot.flywheel::turnOn),
                instant(()->robot.turret.turretToPos((double)210/295)),
                waitMs(2000),
                fire(),
                follow(robot.turret.follower, gardP1()),
                follow(robot.turret.follower, gard()),
                waitMs(300),
                instant(()->robot.turret.turretToPos((double)230/295)),
                follow(robot.turret.follower, cy1p1()),
                follow(robot.turret.follower, cy1()),
                robot.flowerIntake.down(),
                fire(),
                follow(robot.turret.follower, ficy2()),
                waitMs(500),
                follow(robot.turret.follower, fi1R()),
                follow(robot.turret.follower, fi1R2()),
                fire(),
                robot.intake.off(),
                follow(robot.turret.follower, fi2p1()),
                robot.intake.on(),
                follow(robot.turret.follower, fi2()),
                waitMs(1000),
                follow(robot.turret.follower, fi2R()),
                follow(robot.turret.follower, fi2R2()),
                waitMs(1000),
                follow(robot.turret.follower, cy3p1()),
                follow(robot.turret.follower, cy3()),
                fire(),
                robot.intake.off(),
                instant(robot.flywheel::turnOff),
                follow(robot.turret.follower, parkp1()),
                follow(robot.turret.follower, park()));
    }
    private Command fire() {
        return sequential(
                instant(robot.blocker::unblock),
                robot.intake.fire(),
                waitMs(500),
                instant(robot.blocker::block),
                robot.intake.on()
        );
    }
    @Override
    public void init() {
        super.init();
        robot.blocker.block();
        robot.flowerIntake.up();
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
        Pose robotPose = robot.turret.follower.pose();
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
    public Path fi1R(){
        return Paths.line(ficy2,fi1R).constant(fi1R);}

    public Path fi1R2(){
        return Paths.line(fi1R,fi1R2).constant(fi1R2);}

    public Path fi2p1() {
        return Paths.line(fi1R2, fi2p1).constant(fi2p1);
    }

    public Path fi2() {
        return Paths.curve(start, fi2p1control1, fi2p1control2, fi2).constant(fi2);
    }

    public Path fi2R(){
        return Paths.line(fi2,fi2R).constant(fi2R);}
    public Path fi2R2(){
        return Paths.line(fi2R,fi2R2).constant(fi2R2);}

    public Path cy3p1() {
        return Paths.line(fi2R2, cy3p1).constant(cy3p1);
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

