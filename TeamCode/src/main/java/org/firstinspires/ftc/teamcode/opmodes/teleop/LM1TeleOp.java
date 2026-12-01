package org.firstinspires.ftc.teamcode.opmodes.teleop;


import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.opmodes.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;

@TeleOp(name = "LM1 Teleop", group = "League Meet 1")
@Config
public class LM1TeleOp extends RobotOpMode {
    private boolean fCentric = false;

    @Override
    public void init(){
        super.init();

        robot.turret.follower = Constants.create(hardwareMap);
        robot.blocker.block();
        robot.turret.follower.setPose(OpModeStorage.autonomousEndPose);
        robot.turret.follower.update();
    }

    @Override
    public void start(){
        robot.flywheel.turnOn();
    }

    @Override
    public void loop(){

        //fix this for whichever side the red and blue are on for field centric before using and the last one is robot centric for if field centric gets off
        if(OpModeStorage.red && fCentric){
            DrivePowers powers = ManualDrive.fieldCentric(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, robot.turret.follower.pose().heading());
            ManualDrive.driveOrHold(robot.turret.follower, powers);
            robot.turret.follower.manual(powers);
        }else if(fCentric){
            DrivePowers powers = ManualDrive.fieldCentric(gamepad1.left_stick_y, gamepad1.left_stick_x, -gamepad1.right_stick_x, robot.turret.follower.pose().heading());
            ManualDrive.driveOrHold(robot.turret.follower, powers);
            robot.turret.follower.manual(powers);
        }else{
            robot.turret.follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        }

        if(gamepad1.rightTriggerWasPressed()) robot.intake.on().schedule();
        if(gamepad1.rightTriggerWasReleased()) robot.intake.off().schedule();
        if(gamepad1.dpadLeftWasPressed()){
            robot.blocker.unblock();
            robot.intake.reverse().schedule();
        }
        if(gamepad1.dpadLeftWasReleased()){
            robot.blocker.block();
            robot.intake.off().schedule();
        }

        if(gamepad1.aWasPressed()) robot.turret.turretToPos(.98);
        if(gamepad1.xWasPressed()) robot.turret.turretToPos(((double)160/250));
        if(gamepad1.yWasPressed()) robot.turret.turretToPos(((double)115/250));
        if(gamepad1.rightBumperWasPressed()) robot.turret.toggleTracking();
        
        if(gamepad1.leftTriggerWasPressed()) {
            robot.blocker.unblock();
            robot.intake.fire().schedule();
        }
        if (gamepad1.leftTriggerWasReleased()) {
            robot.blocker.block();
            if(!(gamepad1.right_trigger > .15)) robot.intake.off().schedule();
        }

        if(gamepad1.leftBumperWasPressed()) robot.flowerIntake.toggle().schedule();

        if(gamepad1.dpadUpWasPressed()) robot.flywheel.setTarget(robot.flywheel.target +=20);
        if(gamepad1.dpadDownWasPressed()) robot.flywheel.setTarget(robot.flywheel.target -=20);

        if(gamepad1.bWasPressed()) robot.flywheel.toggle();

        if(gamepad1.backWasPressed()) fCentric = !fCentric;

        if(gamepad1.startWasPressed() && OpModeStorage.red){
            robot.turret.relocalizeToRedGarden();
        }
        if(gamepad1.startWasPressed()&& !OpModeStorage.red){
            robot.turret.relocalizeToBlueGarden();
        }

        //in case of alliance being saved incorrectly or for testing
        if(gamepad2.yWasPressed()) OpModeStorage.red = !OpModeStorage.red;

        if(gamepad2.aWasPressed()) robot.turret.swapHive();

        robot.turret.follower.update();
        Scheduler.execute();

        Pose robotPose = robot.turret.follower.pose();
        telemetry.addData("Red Alliance", OpModeStorage.red);
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Flywheel Velocity Target", robot.flywheel.target);
    }
}
