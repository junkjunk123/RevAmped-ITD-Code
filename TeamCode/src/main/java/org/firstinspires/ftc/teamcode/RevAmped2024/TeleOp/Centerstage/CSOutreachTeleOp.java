package org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.Centerstage;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.components.CommandScheduler.Old.DelayManagerOld;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.purepursuit.util.Range;

@TeleOp(name = "CS BabyOp", group = "Game")
@Disabled
public class CSOutreachTeleOp extends OpMode {
    RobotRevAmpedCS robot;
    SampleMecanumDrive drive;
    RevAmpedGamepad gamepad_1;
    RevAmpedGamepad gamepad_2;
    DelayManagerOld delays;

    float speed = 0.75f;
    boolean override;

    boolean allowRotation = false;

    double frontRightPow = 0;
    double frontLeftPow = 0;
    double backRightPow = 0;
    double backLeftPow = 0;

    float rotation = 0f;

    @Override
    public void init() {
        robot = new RobotRevAmpedCS(this);
        drive = new SampleMecanumDrive(hardwareMap);
        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        gamepad_2 = new RevAmpedGamepad(gamepad2);
        delays = new DelayManagerOld();
    }

    @Override
    public void loop() {
        gamepad_1.update();
        gamepad_2.update();
        delays.update();

        allowRotation = gamepad_2.a.isToggled();

        rotation = gamepad_1.right_stick_x / 2;

        if (gamepad_1.dpad_up.isTrue()) {
            if (allowRotation) {
                drive.driveForwardRotation(speed, rotation);
            } else {
                drive.driveForward(speed);
            }
        } else {
            drive.setPower(0f,0f);
        }

        if (gamepad_1.dpad_left.isTrue()) {
            if (allowRotation) {
                drive.driveLeftRotation(speed, rotation);
            } else {
                drive.driveLeft(speed);
            }
        } else {
            drive.setPower(0,0);
        }

        if (gamepad_1.dpad_down.isTrue()) {
            if (allowRotation) {
                drive.driveBackwardRotation(speed, rotation);
            } else {
                drive.driveBackward(speed);
            }
        } else {
            drive.setPower(0,0);
        }

        if (gamepad_1.dpad_right.isTrue()) {
            if (allowRotation) {
                drive.driveRightRotation(speed, rotation);
            } else {
                drive.driveRight(speed);
            }
        } else {
            drive.setPower(0,0);
        }

        if (gamepad2.dpad_right){
            speed = Range.clip(speed*1.5f, 0, 1);
        }

        if (gamepad2.dpad_left){
            speed = Range.clip(speed/1.5f, 0, 1);
        }

        if (gamepad_2.right_bumper.isToggled()){
            drive.setPowers(0,0,0,0);
        }
        // hold in order to stop it
    }
}
