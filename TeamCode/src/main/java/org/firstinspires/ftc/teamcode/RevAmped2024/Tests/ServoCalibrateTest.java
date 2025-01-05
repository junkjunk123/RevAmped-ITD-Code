package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import java.text.DecimalFormat;

import revAmped.components.GamepadDevices.Button;

@Config
@TeleOp(name = "ServoCalibrateTest", group = "Test")
public class ServoCalibrateTest extends LinearOpMode {
    private Servo servo;
    private AnalogInput analog;
    private final static float MIN_SERVO_TICK = 1;
    private final static DecimalFormat numberFormatter = new DecimalFormat("#.###");
    public static int port = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        servo = hardwareMap.get(Servo.class, "servo" + port);
        //analog = hardwareMap.get(AnalogInput.class, "servo0_analog");

        telemetry.addData(">>", "Press start to continue");
        telemetry.update();

        waitForStart();
        int posJoy1 = (int) (servo.getPosition() * 255f);
        while(opModeIsActive()) {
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
            servo.setPosition(posJoy1 / 255f);

            telemetry.addData("Servo", "servo0");
            telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RStick");
            telemetry.addData("Position", Integer.toString(posJoy1));
            //telemetry.addData("PWM",
            //        Integer.toString((int) (posJoy1*1805.2/255f+591.68)));
            //telemetry.addData("Analog Voltage", numberFormatter.format(analog.getVoltage()));

            telemetry.update();
            idle();
        }
    }
}
