package org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.Centerstage.SynchronousTesting;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

@Disabled
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "Synchronous", group = "Game")
public class Synchronous extends OpMode {


    RobotRevAmpedCS robot;
    SampleMecanumDrive drive;

    boolean slowMode = false;

    Button B_1 = new Button();
    Button A_1 = new Button();

    @Override
    public void init() {
        robot = new RobotRevAmpedCS(this);
        drive = new SampleMecanumDrive(hardwareMap);
        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void intake() throws InterruptedException {
        robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
        robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
        Thread.sleep(200);
        robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DOWN);
        robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_COLLECT);
        robot.intake.setPower(1f);
    }

    @Override
    public void loop() {
        drive.arcadeDrive(gamepad1, slowMode, 0.15);

        if (B_1.isClicked(gamepad1.b)) {
            try {
                intake();
            } catch (InterruptedException e) {
                throw new RuntimeException(e);
            }
        }
    }

    @Override
    public void stop() {
        robot.close();
    }
}
