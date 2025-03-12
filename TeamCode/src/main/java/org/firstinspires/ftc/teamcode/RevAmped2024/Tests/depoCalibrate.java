package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;

import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.GamepadDevices.Button;

@Disabled
@TeleOp(name = "depoCalibrater", group = "Test")
public class depoCalibrate extends OpMode {
    private RobotRevampedITD robot;
    private final static float MIN_SERVO_TICK = 1;
    Button a = new Button();
    Button b = new Button();
    Button x = new Button();
    Button y = new Button();
    int posJoy1 = (int) (robot.VHSlide.getPosition() * 255f), posJoy2 = (int) (robot.VHSlide.getPosition() * 255f), posJoy3 = (int) (robot.depoArm.getPosition() * 255f), posJoy4 = (int) (robot.depoTilt.getPosition() * 255f);

    @Override
    public void init() {
        robot = new RobotRevampedITD(this, new DelayManager());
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
        } else if (gamepad1.dpad_down && a.canPress(timeStamp)) {
            posJoy3 -= MIN_SERVO_TICK;
        } else if (gamepad1.dpad_up && b.canPress(timeStamp)) {
            posJoy3 += MIN_SERVO_TICK;
        } else if (gamepad1.dpad_left && x.canPress(timeStamp)) {
            posJoy4 -= MIN_SERVO_TICK;
        } else if (gamepad1.dpad_right && y.canPress(timeStamp)) {
            posJoy4 += MIN_SERVO_TICK;
        }

        posJoy1 = Range.clip(posJoy1, 0, 255);
        posJoy2 = Range.clip(posJoy2, 0, 255);
        posJoy3 = Range.clip(posJoy3, 0, 255);
        posJoy4 = Range.clip(posJoy4, 0, 255);
        robot.VHSlide.setPosition(posJoy1 / 255f);
        robot.depoArm.setPosition(posJoy3 / 255f);
        robot.depoTilt.setPosition(posJoy4 / 255f);

        telemetry.addData("Servo", "servo0");
        telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RStick");
        telemetry.addData("Position_MGN", Integer.toString(posJoy2));
        telemetry.addData("Position_Slide", Integer.toString(posJoy1));
        telemetry.addData("Position_Arm", Integer.toString(posJoy3));
        telemetry.addData("Position_Wrist", Integer.toString(posJoy4));
        telemetry.update();
    }
}
