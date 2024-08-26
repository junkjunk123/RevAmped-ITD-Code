package org.firstinspires.ftc.teamcode.RevAmped2022.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import java.text.DecimalFormat;

import revAmped.components.Button;
import revAmped.components.ITDMechanisms.RobotRevampedITD;

@TeleOp(name = "EncoderTester", group = "Test")
@Disabled
public class EncoderTest extends LinearOpMode {
    private final static DecimalFormat integerFormatter = new DecimalFormat("######");

    @Override
    public void runOpMode() throws InterruptedException {
        RobotRevampedITD robot = new RobotRevampedITD(this);

        robot.driveLeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.driveLeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.driveRightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.driveRightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        int driveLeftFrontInitialPosition = robot.driveLeftFront.getCurrentPosition();
        int driveLeftBackInitialPosition = robot.driveLeftBack.getCurrentPosition();
        int driveRightFrontInitialPosition = robot.driveRightFront.getCurrentPosition();
        int driveRightBackInitialPosition = robot.driveRightBack.getCurrentPosition();

        waitForStart();

        while (opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            if (gamepad1.start && Button.BTN_START.canPress(timeStamp)) {

                driveLeftFrontInitialPosition = robot.driveLeftFront.getCurrentPosition();
                driveLeftBackInitialPosition = robot.driveLeftBack.getCurrentPosition();
                driveRightFrontInitialPosition = robot.driveRightFront.getCurrentPosition();
                driveRightBackInitialPosition = robot.driveRightBack.getCurrentPosition();


                idle();
            } else if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                break;
            }

            telemetry.addData("Test", "Encoder");
            telemetry.addData("Front",
                    "Left:" + integerFormatter.format(robot.driveLeftFront.getCurrentPosition() - driveLeftFrontInitialPosition) +
                            " Right:" + integerFormatter.format(robot.driveRightFront.getCurrentPosition() - driveRightFrontInitialPosition));
            telemetry.addData("Back",
                    "Left:" + integerFormatter.format(robot.driveLeftBack.getCurrentPosition() - driveLeftBackInitialPosition) +
                            " Right:" + integerFormatter.format(robot.driveRightBack.getCurrentPosition() - driveRightBackInitialPosition));
            telemetry.addData("Reset", "Start");
            telemetry.addData("Back", "LeftStick");
            telemetry.update();
            idle();
        }

        robot.driveLeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveLeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveRightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveRightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        idle();
    }
}
