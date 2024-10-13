package org.firstinspires.ftc.teamcode.RevAmped2022.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.text.DecimalFormat;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.ITDMechanisms.RobotRevampedITD;

@TeleOp(name = "PinpointEncoderTester", group = "Test")
public class PinpointEncoderTest extends LinearOpMode {
    private final static DecimalFormat integerFormatter = new DecimalFormat("######");

    @Override
    public void runOpMode() throws InterruptedException {
        RobotRevampedITD robot = new RobotRevampedITD(this);

        waitForStart();

        while (opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            if (gamepad1.start && Button.BTN_START.canPress(timeStamp)) {
                idle();
            } else if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                break;
            }

            telemetry.addData("Pos:",
                    "X:" + integerFormatter.format(robot.pinpoint.getSensor().getEncoderX()) +
                            "Y:" + integerFormatter.format(robot.pinpoint.getSensor().getEncoderY()));
            telemetry.update();
            idle();
        }
        idle();
    }
}