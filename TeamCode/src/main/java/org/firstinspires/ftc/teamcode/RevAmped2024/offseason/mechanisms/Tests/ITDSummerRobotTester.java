package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Depo.Depo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Depo.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.HslideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.HSlideLockServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.Intake;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Robot;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.VslideMotor;

import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.Misc.Globals;

@TeleOp
public class ITDSummerRobotTester extends ITDRevAmpedOpMode {

    private Robot robot;
    private Depo depo;
    private Intake intake;
    private RevAmpedGamepad gamepad_1;
    private RevAmpedGamepad gamepad_2;
    private Robot summerbot;
    private int motorPosition;
    private float servoPosition;

    private enum tests {
        MOTOR_TEST,
        SERVO_TEST,
        NONE;
    }
    private enum motors {
        HSLIDE,
        VSLIDE,
        NONE;
    }
    private enum servos{
        IN_TURRET,
        IN_MAIN_ARM,
        IN_TILT,
        IN_WRIST,
        IN_CLAW,
        LOCK,
        DP_ARM,
        DP_EXTENSION,
        DP_CLAW,
        NONE;

    }
    private tests currentTests = tests.SERVO_TEST;
    private motors currentMotor = motors.HSLIDE;
    private servos currentServo = servos.IN_TURRET;
    public void ITDMotorTest() {
        if (gamepad_1.right_bumper.isPress()) {
            currentMotor = motors.values()[currentMotor.ordinal() + 1];
            telemetry.addData("Current Motor",currentMotor);
        }
        if(gamepad_1.a.isPress()){
            motorPosition+=1;
            telemetry.addData("Motor Position",motorPosition);
        }
        if(gamepad_1.b.isPress()){
            motorPosition-=1;
            telemetry.addData("Motor Position",motorPosition);
        }
        switch (currentMotor) {
            case HSLIDE -> {
                robot.hslides().runToPosition(motorPosition);
            }
            case VSLIDE -> {
                robot.vslides().runToPosition(motorPosition);
            }
        }
    }
    public void ITDServoTest(){
        if(gamepad_1.right_bumper.isPress()){
            currentServo = servos.values()[currentServo.ordinal()+1];
            telemetry.addData("Current Servo",currentServo);
        }
        if(gamepad_1.a.isPress()){
            servoPosition+=1/255f;
            telemetry.addData("Servo Position",servoPosition);
        }
        if(gamepad_1.b.isPress()){
            servoPosition-=1/255f;
            telemetry.addData("Servo Position",servoPosition);
        }
        switch(currentServo){
            case LOCK -> {
                robot.lockServo().setPosition(servoPosition);
            }
            case DP_ARM -> {
                robot.depoArm().setPosition(servoPosition);
            }
            case DP_CLAW -> {
                robot.depoClaw().setPosition(servoPosition);
            }
            case DP_EXTENSION -> {
                robot.depoMGN().setPosition(servoPosition);
            }
            case IN_CLAW -> {
                robot.intakeClaw().setPosition(servoPosition);
            }
            case IN_TILT -> {
                robot.intakeTilt().setPosition(servoPosition);
            }
            case IN_WRIST -> {
                robot.intakeWrist().setPosition(servoPosition);
            }
            case IN_TURRET -> {
                robot.intakeTurret().setPosition(servoPosition);
            }
            case IN_MAIN_ARM -> {
                robot.intakeArm().setPosition(servoPosition);
            }
        }
    }
    @Override
    public void RevAmpedInit(){
        summerbot = new Robot(this, Globals.AllianceColor.None);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        gamepad_2 = new RevAmpedGamepad(gamepad2);
        motorPosition = 0;
        servoPosition = 0.5f;
    }

    @Override
    public void RevAmpedLoop(){

        //universal controls
        if(gamepad_1.left_bumper.isPress()){
            currentTests = tests.values()[currentTests.ordinal()+1]; //cycles through the tests when GP1 Left bumper is pressed
            telemetry.addData("Current Test",currentTests);
        }
        switch(currentTests){
            case MOTOR_TEST -> ITDMotorTest();
            case SERVO_TEST -> ITDServoTest();
        }
    }

    @Override
    public void update() {
        telemetry.update();
    }

    @Override
    public Robot.OpModeType getOpModeType() {
        return null;
    }
}
