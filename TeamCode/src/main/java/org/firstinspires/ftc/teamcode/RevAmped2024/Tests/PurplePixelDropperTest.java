package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;

import revAmped.components.GamepadDevices.Button;

@Disabled
@TeleOp(name = "ServoCalibrater", group = "Test")
public class PurplePixelDropperTest extends LinearOpMode {
    private Servo purplePixelDropper;
    /*
    private Servo purplePixelDropper2;
    private Servo purplePixelDropper3;
    private Servo purplePixelDropper4;

     */
    private vSlideMotor vslides;
    private final static float MIN_SERVO_TICK = 1;
    Button a = new Button(), b = new Button(), x = new Button(), y = new Button();

    @Override
    public void runOpMode() throws InterruptedException {
        purplePixelDropper = hardwareMap.get(Servo.class, "depoTilt");
        /*
        purplePixelDropper2 = hardwareMap.get(Servo.class, "depoTilt");
        purplePixelDropper3 = hardwareMap.get(Servo.class, "VH_MGN_Right");
        purplePixelDropper4 = hardwareMap.get(Servo.class, "VH_MGN_Left");

         */

        long timestamp = 0;
        int posJoy1 = (int) (purplePixelDropper.getPosition() * 255f);
        int posJoy2 = 43; //(int) (purplePixelDropper2.getPosition() * 255f);
        int posJoy3 = 194;//(int) (purplePixelDropper3.getPosition() * 255f);
        int posJoy4 = 194;//(int) (purplePixelDropper4.getPosition() * 255f);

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
                //posJoy2 += MIN_SERVO_TICK;
            } else if (gamepad1.a && Button.BTN_MIN.canPress(timeStamp)) {
                //posJoy2 = 255;
                //posJoy1 = 255;
                //posJoy2 -= MIN_SERVO_TICK;
            } else if (gamepad1.right_stick_button && Button.BTN_MID.canPress(timeStamp)) {
                //posJoy1 = 128;
                //posJoy2 = 128;
            } else if (gamepad1.dpad_down && x.canPress(timeStamp)) {
                //posJoy3 += MIN_SERVO_TICK;
                //posJoy4 += MIN_SERVO_TICK;
            } else if (gamepad1.dpad_up && y.canPress(timeStamp)) {
                //posJoy3 -= MIN_SERVO_TICK;
                //posJoy4 -= MIN_SERVO_TICK;
            }

            posJoy1 = Range.clip(posJoy1, 0, 255);
            purplePixelDropper.setPosition((float) posJoy1 / 255f);
            /*
            posJoy2 = Range.clip(posJoy2, 0, 255);
            purplePixelDropper2.setPosition((float) posJoy2 / 255f);
            posJoy3 = Range.clip(posJoy3, 0, 255);
            purplePixelDropper3.setPosition((float) posJoy3 / 255f);
            posJoy4 = Range.clip(posJoy4, 0, 255);
            purplePixelDropper4.setPosition((float) posJoy4 / 255f);

             */

            telemetry.addData("Servo", "servos");
            telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RStick");
            telemetry.addData("tilt", posJoy1);
            /*
            telemetry.addData("tilt", posJoy2);
            telemetry.addData("right", posJoy3);
            telemetry.addData("left", posJoy4);

             */
            //telemetry.addData("vslides",vslides.getAveragedPosition());
            telemetry.update();
            idle();
        }
    }
}