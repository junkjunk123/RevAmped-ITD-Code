package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.GamepadDevices.Button;

@TeleOp(name = "ServoCalibrater", group = "Test")
public class PurplePixelDropperTest extends LinearOpMode {
    private Servo purplePixelDropper;
    private Servo purplePixelDropper1;
    private final static float MIN_SERVO_TICK = 1;
    Button a, b, x, y;

    @Override
    public void runOpMode() throws InterruptedException {
        purplePixelDropper = hardwareMap.get(Servo.class, "depoArm");
        purplePixelDropper1 = hardwareMap.get(Servo.class, "depoTilt");

        long timestamp = 0;
        int posJoy1 = (int) (purplePixelDropper.getPosition() * 255f);

        waitForStart();

        while (opModeIsActive()) {

            long timeStamp = System.currentTimeMillis();

            //calibration
            if (gamepad1.x && Button.BTN_MINUS.canPress4Short(timeStamp)) {
                posJoy1 -= MIN_SERVO_TICK;
            } else if (gamepad1.b && Button.BTN_PLUS.canPress4Short(timeStamp)) {
                posJoy1 += MIN_SERVO_TICK;
            } else if (gamepad1.y && Button.BTN_MAX.canPress(timeStamp)) {
                posJoy1 = 255;
            } else if (gamepad1.a && Button.BTN_MIN.canPress(timeStamp)) {
                posJoy1 = 0;
            } else if (gamepad1.right_stick_button && Button.BTN_MID.canPress(timeStamp)) {
                posJoy1 = 128;
            }
            posJoy1 = Range.clip(posJoy1, 0, 255);
            purplePixelDropper.setPosition(posJoy1 / 255f);

            telemetry.addData("Servo", "depoArm");
            telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RStick");
            telemetry.addData("ArmPosition", Integer.toString(posJoy1));
            telemetry.addData("TiltPosition", purplePixelDropper1.getPosition() * 255);
            telemetry.update();
            idle();
        }
    }
}