package org.firstinspires.ftc.teamcode.TeleOp;
import static java.lang.Math.abs;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.arcrobotics.ftclib.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Intake Test", group = "Teleop")
public class IntakeTest extends LinearOpMode {


    public static MotorEx motor;

    private GamepadEx gp1;


    public void runOpMode() throws InterruptedException{


        motor = new MotorEx(this.hardwareMap, "IntakeMotor", Motor.GoBILDA.RPM_1150);

        gp1 = new GamepadEx(gamepad1);


        waitForStart();


        while (opModeIsActive()) {

            gp1.readButtons();
            if (gp1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.1){
                motor.set(-1);
            }

            else if (gp1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.1){
                motor.set(1);
            }
            else{
                motor.set(0);
            }



            telemetry.addData("LeftX:", gp1.getLeftX());
            telemetry.addData("LeftY:", gp1.getLeftY());
            telemetry.addData("RightX:", gp1.getRightX());
            telemetry.addData("Trigger", gp1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER));

            telemetry.update();
        }

    }

}