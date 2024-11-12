package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import revAmped.components.Hardware.HwSwitch;

@TeleOp(name = "SlideCalibrater", group = "Test")
public class SlideCalibrate extends OpMode {
    DcMotorEx motor;
    DcMotorEx slides;
    HwSwitch limitSwitch;

    @Override
    public void init() {
        slides = hardwareMap.get(DcMotorEx.class, "slides");
        motor = hardwareMap.get(DcMotorEx.class, "motor");
        limitSwitch = new HwSwitch(hardwareMap, "hswitch",true);
    }

    @Override
    public void loop() {
        telemetry.addData("pos",motor.getCurrentPosition());
        telemetry.addData("hswitch",limitSwitch.isTouch());
        telemetry.update();

        if (gamepad1.a) {
            motor.setPower(1f);
        }
    }
}
