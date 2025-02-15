package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import java.text.DecimalFormat;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.Hardware.HwMotor;

@Config
@TeleOp(name = "ServoCalibrateTest", group = "Test")
public class ServoCalibrateTest extends LinearOpMode {
    private Servo servo;
    private RevAmpedGamepad gamepad_1;
    private DcMotor intake;
    private DcMotor hslides;
    private AnalogInput analog;
    public static int TICK_CHANGE = 1;
    private final static DecimalFormat numberFormatter = new DecimalFormat("#.###");
    public static int port = 0;
    private int prevPort = 0;
    public static boolean isControlHub = true;

    @Override
    public void runOpMode() throws InterruptedException {
        if (isControlHub) {
            servo = hardwareMap.get(Servo.class, "servo" + port);
        } else {
            servo = hardwareMap.get(Servo.class, "servo" + (port + 6));
        }
        prevPort = port;
        intake = hardwareMap.get(DcMotor.class, "intake");
        hslides = hardwareMap.get(DcMotor.class, "hslides");
        //analog = hardwareMap.get(AnalogInput.class, "servo0_analog");
        gamepad_1 = new RevAmpedGamepad(gamepad1);

        telemetry.addData(">>", "Press start to continue");
        telemetry.update();

        waitForStart();
        int posJoy1 = (int) (servo.getPosition() * 255f);
        while(opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            if (port != prevPort) {
                if (isControlHub) {
                    servo = hardwareMap.get(Servo.class, "servo" + port);
                } else {
                    servo = hardwareMap.get(Servo.class, "servo" + (port + 6));
                }
                posJoy1 = (int) (servo.getPosition() * 255f);
                prevPort = port;
            }

            //calibration
            if (gamepad1.x && Button.BTN_MINUS.canPress4Short(timeStamp)) {
                posJoy1 -= TICK_CHANGE;
            } else if (gamepad1.b && Button.BTN_PLUS.canPress4Short(timeStamp)) {
                posJoy1 += TICK_CHANGE;
            } else if (gamepad1.y && Button.BTN_MAX.canPress(timeStamp)) {
                posJoy1 = 255;
            } else if (gamepad1.a && Button.BTN_MIN.canPress(timeStamp)) {
                posJoy1 = 0;
            } else if (gamepad1.right_stick_button && Button.BTN_MID.canPress(timeStamp)) {
                posJoy1 = 128;
            }
            posJoy1 = Range.clip(posJoy1, 0, 255);
            servo.setPosition(posJoy1 / 255f);

            if (gamepad_1.right_bumper.isPress()) {
                TICK_CHANGE += 5;
                TICK_CHANGE = Range.clip(TICK_CHANGE, 1, 100);
            } else if (gamepad_1.left_bumper.isPress()) {
                TICK_CHANGE -= 5;
                TICK_CHANGE = Range.clip(TICK_CHANGE, 1, 100);
            } else if (gamepad_1.right_stick_button.isPress()) {
                TICK_CHANGE = 1;
            }

            if (gamepad_1.dpad_left.isPress()) {
                intake.setPower(-1f);
            } else if (gamepad_1.dpad_right.isPress()) {
                intake.setPower(0);
            }

            telemetry.addData("Servo", "servo0");
            telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RStick");
            telemetry.addData("Position", Integer.toString(posJoy1));
            telemetry.addData("TICK_CHANGE",TICK_CHANGE);
            //telemetry.addData("PWM",
            //        Integer.toString((int) (posJoy1*1805.2/255f+591.68)));
            //telemetry.addData("Analog Voltage", numberFormatter.format(analog.getVoltage()));

            telemetry.update();
            idle();
        }
    }
}
