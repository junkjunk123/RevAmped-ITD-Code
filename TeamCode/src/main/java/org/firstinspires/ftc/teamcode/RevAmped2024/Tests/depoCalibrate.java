package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.ITDMechanisms.RobotRevampedITD;

@TeleOp(name = "depoCalibrater", group = "Test")
public class depoCalibrate extends OpMode {
    private RobotRevampedITD robot;
    private final static float MIN_SERVO_TICK = 1;
    Button a, b, x, y;
    int posJoy1 = 198, posJoy2 = 95;

    @Override
    public void init() {
        robot = new RobotRevampedITD(this);
    }

    @Override
    public void loop() {
        long timeStamp = System.currentTimeMillis();

        //calibration
        if (gamepad1.x && Button.BTN_MINUS.canPress4Short(timeStamp)) {
            posJoy1 -= MIN_SERVO_TICK;
        } else if (gamepad1.b && Button.BTN_PLUS.canPress4Short(timeStamp)) {
            posJoy1 += MIN_SERVO_TICK;
        } else if (gamepad1.y && Button.BTN_MAX.canPress(timeStamp)) {
            posJoy2 += MIN_SERVO_TICK;
        } else if (gamepad1.a && Button.BTN_MIN.canPress(timeStamp)) {
            posJoy2 -= MIN_SERVO_TICK;
        } else if (gamepad1.right_stick_button && Button.BTN_MID.canPress(timeStamp)) {
            posJoy1 = 128;
        }
        posJoy1 = Range.clip(posJoy1, 0, 255);
        posJoy2 = Range.clip(posJoy2, 0, 255);
        robot.depoArm.setPosition(posJoy1 / 255f);
        robot.depoTilt.setPosition(posJoy2 / 255f);

        telemetry.addData("Servo", "servo0");
        telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RStick");
        telemetry.addData("Position", Integer.toString(posJoy1));
        telemetry.addData("Position_tilt", Integer.toString(posJoy2));
        telemetry.update();
    }
}
