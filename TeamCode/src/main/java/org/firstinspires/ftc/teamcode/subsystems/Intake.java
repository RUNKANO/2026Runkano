package org.firstinspires.ftc.teamcode.subsystems;


import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;

import static com.pedropathing.ivy.commands.Commands.*;
@Config
public class Intake {
    private boolean slowMode = false;
    private Mode mode = Mode.OFF;
    public static double fastPower = -1;
    public static double servoPower = 1;
    public static double offPower = 0;
    public static double reversePower = 1;
    public static double shortReverseTimeMs = 500;

    private final DcMotorEx intakeMotor1, intakeMotor2;

    private final Telemetry telemetry;

    public Intake(Robot robot) {
        intakeMotor1 = robot.hardwareMap.get(DcMotorEx.class, "intake1");
        intakeMotor2 = robot.hardwareMap.get(DcMotorEx.class, "intake2");
        intakeMotor2.setDirection(DcMotorEx.Direction.REVERSE);

        telemetry = robot.telemetry;
    }

    public Command on() {
        return instant(() -> mode = Mode.ON).requiring(intakeMotor1,intakeMotor2);
    }

    public Command off() {
        return instant(() -> mode = Mode.OFF).requiring(intakeMotor1,intakeMotor2);
    }

    public Command reverse() {
        return instant(() -> mode = Mode.REVERSE).requiring(intakeMotor1, intakeMotor2);
    }
    public Command fire(){
        return instant(() -> mode = Mode.FIRE).requiring(intakeMotor1, intakeMotor2);
    }

    public Command shortReverse() {
        return reverse().then(waitMs(shortReverseTimeMs)).then(on());
    }

    public Command toggle() {
        return conditional(() -> mode == Mode.OFF, on(), off());
    }

    public void slowDown() {
        slowMode = true;
    }

    public void speedUp() {
        slowMode = false;
    }
    public void setPower(double power){
        intakeMotor2.setVelocity(power*2500);
    }
    public void firePower(double power){
        intakeMotor1.setVelocity(power*2500);
        intakeMotor2.setVelocity(power*2500);
    }
    public void reversePower(double power){
        intakeMotor1.setVelocity(power*2500);
        intakeMotor2.setVelocity(power*2500);
    }

    public Command periodic() {

        return infinite(() -> {
            switch (mode) {
                case FIRE:
                    firePower(fastPower);
                    break;
                case ON:
                    setPower(fastPower);
                    break;
                case OFF:
                    firePower(offPower);
                    break;
                case REVERSE:
                    reversePower(reversePower);
                    break;
            }

            telemetry.addData("Intake 1 Milliamps", intakeMotor1.getCurrent(CurrentUnit.MILLIAMPS));
            telemetry.addData("Intake 2 Milliamps", intakeMotor2.getCurrent(CurrentUnit.MILLIAMPS));
            telemetry.addData("Total Intake Milliamps", intakeMotor1.getCurrent(CurrentUnit.MILLIAMPS)+intakeMotor2.getCurrent(CurrentUnit.MILLIAMPS));
        });
    }

    enum Mode {
        ON,
        OFF,
        REVERSE,
        FIRE
    }
}
