package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;

import revAmped.components.GamepadDevices.Button;

@TeleOp(name = "ServoCalibrater", group = "Test")
public class PurplePixelDropperTest extends LinearOpMode {
    private Servo purplePixelDropper;
    private Servo purplePixelDropper2;
    private vSlideMotor vslides;
    private final static float MIN_SERVO_TICK = 1;
    Button a, b, x, y;

    @Override
    public void runOpMode() throws InterruptedException {
        purplePixelDropper = hardwareMap.get(Servo.class, "depoArm");
        purplePixelDropper2 = hardwareMap.get(Servo.class, "depoTilt");
        vslides = new vSlideMotor(this, hardwareMap, "vslideMotorBottom","vslideMotorTop", DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD);
        vslides.resetPosition();

        long timestamp = 0;
        int posJoy1 = (int) (purplePixelDropper.getPosition() * 255f);
        int posJoy2 = (int) (purplePixelDropper2.getPosition() * 255f);

        waitForStart();

        while (opModeIsActive()) {

            long timeStamp = System.currentTimeMillis();

            //calibration
            if (gamepad1.x && Button.BTN_MINUS.canPress4Short(timeStamp)) {
                posJoy1 -= MIN_SERVO_TICK;
                //posJoy2 -= MIN_SERVO_TICK;
            } else if (gamepad1.b && Button.BTN_PLUS.canPress4Short(timeStamp)) {
                posJoy1 += MIN_SERVO_TICK;
                //posJoy2 += MIN_SERVO_TICK;
            } else if (gamepad1.y && Button.BTN_MAX.canPress(timeStamp)) {
                //posJoy2 = 0;
                //posJoy1 = 0;
                posJoy2 += MIN_SERVO_TICK;
            } else if (gamepad1.a && Button.BTN_MIN.canPress(timeStamp)) {
                //posJoy2 = 255;
                //posJoy1 = 255;
                posJoy2 -= MIN_SERVO_TICK;
            } else if (gamepad1.right_stick_button && Button.BTN_MID.canPress(timeStamp)) {
                posJoy1 = 128;
                posJoy2 = 128;
            }

            posJoy1 = Range.clip(posJoy1, 0, 255);
            purplePixelDropper.setPosition((float) posJoy1 / 255f);

            posJoy2 = Range.clip(posJoy2, 0, 255);
            purplePixelDropper2.setPosition((float) posJoy2 / 255f);

            telemetry.addData("Servo", "servos");
            telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RStick");
            telemetry.addData("depoArm", posJoy1);
            telemetry.addData("depoWrist", posJoy2);
            telemetry.addData("vslides",vslides.getAveragedPosition());
            telemetry.update();
            idle();
        }
    }
}