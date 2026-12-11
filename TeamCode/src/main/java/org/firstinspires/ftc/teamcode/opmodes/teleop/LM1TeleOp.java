package org.firstinspires.ftc.teamcode.opmodes.teleop;


import static com.sun.tools.javac.jvm.ByteCodes.error;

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
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "LM1 Teleop", group = "League Meet 1")
@Config
public class LM1TeleOp extends RobotOpMode {
    private static final double kP =.25;
    private static final double ANGLE_TOLERANCE_RADS = .01;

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
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double rotate = -gamepad1.right_stick_x;

        if(gamepad1.left_trigger>.3){
            //error in heading in radians
            double error = (Math.atan2(robot.turret.trackTarget.x() - robot.turret.follower.pose().x(), robot.turret.trackTarget.y() - robot.turret.follower.pose().y())+Math.PI) - robot.turret.follower.pose().heading();
            if(Math.abs(error) > ANGLE_TOLERANCE_RADS){
                rotate = error * kP+(Math.signum(error)*.07);
            }else{
                robot.blocker.unblock();
                robot.intake.fire().schedule();
            }
        }
        if (gamepad1.leftTriggerWasReleased()) {
            robot.blocker.block();
            if(!(gamepad1.right_trigger > .15)) robot.intake.off().schedule();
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

        if(gamepad1.aWasPressed()) robot.turret.turretToPos((double)30/295);
        if(gamepad1.xWasPressed()) robot.turret.turretToPos(1);
        if(gamepad1.yWasPressed()) robot.turret.toggleTracking();
        if(gamepad1.rightBumperWasPressed()) robot.flowerIntake.toggle.start();
 ;
        if(gamepad1.leftBumperWasPressed()){
            robot.blocker.unblock();
            robot.intake.fire().schedule();
        }
        if(gamepad1.leftBumperWasReleased()){
            robot.blocker.block();
            robot.intake.off().schedule();
        }

        if(gamepad1.dpadUpWasPressed()) robot.flywheel.setTarget(robot.flywheel.target +=20);
        if(gamepad1.dpadDownWasPressed()) robot.flywheel.setTarget(robot.flywheel.target -=20);

        if(gamepad1.bWasPressed()) robot.flywheel.toggle();

        if(gamepad1.startWasPressed()){
            if(!OpModeStorage.red) {
                robot.turret.relocalizeToBlueGarden();
            }else{
                robot.turret.relocalizeToRedGarden();
            }
        }

        //in case of alliance being saved incorrectly or for testing
        if(gamepad2.yWasPressed()) OpModeStorage.red = !OpModeStorage.red;

        if(gamepad2.aWasPressed()) robot.turret.swapHive();

        robot.turret.follower.manual(forward, strafe, rotate);
        robot.turret.follower.update();
        Scheduler.execute();

        telemetry.addData("error: ", error);
        telemetry.addData("Red Alliance", OpModeStorage.red);
        telemetry.addData("Flywheel Velocity Target", robot.flywheel.target);
    }
}
