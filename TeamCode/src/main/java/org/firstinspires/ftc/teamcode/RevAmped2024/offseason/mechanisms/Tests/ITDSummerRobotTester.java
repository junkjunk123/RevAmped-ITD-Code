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
        telemetry.addData("Motor test","yay");
        if (gamepad_1.right_bumper.isPress()) {
            currentMotor = motors.values()[(currentMotor.ordinal() + 1)%motors.values().length];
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
                summerbot.hslides().runToPosition(motorPosition);
            }
            case VSLIDE -> {
                summerbot.vslides().runToPosition(motorPosition);
            }
        }
    }
    public void ITDServoTest(){
        telemetry.addData("Servo test",currentServo);
        telemetry.addData("index",currentServo.ordinal());
        telemetry.addData("position",servoPosition);
        if(gamepad_1.right_bumper.isPress()){
            currentServo = servos.values()[(currentServo.ordinal()+1)%servos.values().length];
            telemetry.addData("Current Servo",currentServo);
        }
        if(gamepad_1.a.isPress()){
            servoPosition+=1/255f;
        }
        if(gamepad_1.b.isPress()){
            servoPosition-=1/255f;
        }
        switch(currentServo){
            case LOCK -> {
                summerbot.lockServo().setPosition(servoPosition);
            }
            case DP_ARM -> {
                summerbot.depoArm().setPosition(servoPosition);
            }
            case DP_CLAW -> {
                summerbot.depoClaw().setPosition(servoPosition);
            }
            case DP_EXTENSION -> {
                summerbot.depoMGN().setPosition(servoPosition);
            }
            case IN_CLAW -> {
                summerbot.intakeClaw().setPosition(servoPosition);
            }
            case IN_TILT -> {
                summerbot.intakeTilt().setPosition(servoPosition);
            }
            case IN_WRIST -> {
                summerbot.intakeWrist().setPosition(servoPosition);
            }
            case IN_TURRET -> {
                summerbot.intakeTurret().setPosition(servoPosition);
            }
            case IN_MAIN_ARM -> {
                summerbot.intakeArm().setPosition(servoPosition);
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
        telemetry.addData("Current Test", currentTests);

        //universal controls
        if(gamepad_1.left_bumper.isPress()){
            currentTests = tests.values()[(currentTests.ordinal()+1)%tests.values().length]; //cycles through the tests when GP1 Left bumper is pressed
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
        gamepad_1.update();
        gamepad_2.update();
    }

    @Override
    public Robot.OpModeType getOpModeType() {
        return Robot.OpModeType.TEST;
    }
}
