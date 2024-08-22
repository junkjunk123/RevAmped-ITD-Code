package org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import revAmped.components.Delay;
import revAmped.components.DelayManager;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.RevAmpedGamepad;
import revAmped.config.ITDConstants;

@TeleOp(name = "ITD TeleOp", group = "Game")
public class ITDTeleOp extends OpMode {
    RobotRevampedITD robot;
    SampleMecanumDrive drive;
    RevAmpedGamepad gamepad_1;
    RevAmpedGamepad gamepad_2;
    DelayManager delays;

    @Override
    public void init() {
        robot = new RobotRevampedITD(this);
        drive = new SampleMecanumDrive(hardwareMap);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        gamepad_2 = new RevAmpedGamepad(gamepad2);
        delays = new DelayManager();

        robot.setBulkReadManual();
    }

    @Override
    public void loop() {
        robot.clearBulkCache();
        gamepad_1.update();
        gamepad_2.update();
        delays.update();

        drive.arcadeDrive(gamepad1, gamepad_1.a.isToggled(), ITDConstants.SLOW_MULT, 0.15);

        if (gamepad1.a) {
            robot.driveRightBack.setPower(1f);
        } else if (gamepad1.x) {
            robot.driveLeftFront.setPower(1f);
        } else if (gamepad1.b) {
            robot.driveRightFront.setPower(1f);
        } else if (gamepad1.y) {
            robot.driveLeftBack.setPower(1f);
        }
    }
}
