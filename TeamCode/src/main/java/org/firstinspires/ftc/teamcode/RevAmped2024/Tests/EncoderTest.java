package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;

import java.text.DecimalFormat;

import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.GamepadDevices.Button;

@Disabled
@TeleOp(name = "EncoderTester", group = "Test")
public class EncoderTest extends LinearOpMode {
    private final static DecimalFormat integerFormatter = new DecimalFormat("######");

    private DcMotorEx driveLeftFront;
    private DcMotorEx driveLeftBack;
    private DcMotorEx driveRightFront;
    private DcMotorEx driveRightBack;

    @Override
    public void runOpMode() throws InterruptedException {
        RobotRevampedITD robot = new RobotRevampedITD(this, new DelayManager());

        driveLeftFront = hardwareMap.get(DcMotorEx.class, "motor_lf");
        driveLeftBack = hardwareMap.get(DcMotorEx.class, "motor_lb");
        driveRightFront = hardwareMap.get(DcMotorEx.class, "motor_rf");
        driveRightBack = hardwareMap.get(DcMotorEx.class, "motor_rb");

        driveLeftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        driveLeftBack.setDirection(DcMotorSimple.Direction.REVERSE);

        driveLeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        driveLeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        driveRightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        driveRightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        int driveLeftFrontInitialPosition = driveLeftFront.getCurrentPosition();
        int driveLeftBackInitialPosition = driveLeftBack.getCurrentPosition();
        int driveRightFrontInitialPosition = driveRightFront.getCurrentPosition();
        int driveRightBackInitialPosition = driveRightBack.getCurrentPosition();

        waitForStart();

        while (opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            if (gamepad1.start && Button.BTN_START.canPress(timeStamp)) {

                driveLeftFrontInitialPosition = driveLeftFront.getCurrentPosition();
                driveLeftBackInitialPosition = driveLeftBack.getCurrentPosition();
                driveRightFrontInitialPosition = driveRightFront.getCurrentPosition();
                driveRightBackInitialPosition = driveRightBack.getCurrentPosition();


                idle();
            } else if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                break;
            }

            telemetry.addData("Test", "Encoder");
            telemetry.addData("Front",
                    "Left:" + integerFormatter.format(driveLeftFront.getCurrentPosition() - driveLeftFrontInitialPosition) +
                            " Right:" + integerFormatter.format(driveRightFront.getCurrentPosition() - driveRightFrontInitialPosition));
            telemetry.addData("Back",
                    "Left:" + integerFormatter.format(driveLeftBack.getCurrentPosition() - driveLeftBackInitialPosition) +
                            " Right:" + integerFormatter.format(driveRightBack.getCurrentPosition() - driveRightBackInitialPosition));
            telemetry.addData("Reset", "Start");
            telemetry.addData("Back", "LeftStick");
            telemetry.update();
            idle();
        }

        driveLeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        driveLeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        driveRightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        driveRightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        idle();
    }
}
