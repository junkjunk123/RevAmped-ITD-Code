package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;

@TeleOp(name = "SlideCalibrater", group = "Test")
public class SlideCalibrate extends OpMode {
    HwSlide hslides;
    vSlideMotor vslides;
    HwSwitch vswitch;
    long timestamp = 0;

    @Override
    public void init() {
        hslides = new HwSlide(hardwareMap, "hslides", DcMotorSimple.Direction.FORWARD);
        //vswitch = new HwSwitch(hardwareMap, "vswitch",true, false);
        vslides = new vSlideMotor(this, "vslideMotorLeft","vslideMotorRight", DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD);
        vslides.resetPosition();
        hslides.resetPosition();
    }

    @Override
    public void loop() {
        hslides.update();
        vslides.update();

        timestamp = System.currentTimeMillis();


        if (gamepad1.a && Button.BTN_START.canPress(timestamp)) {
            vslides.runToPosition(830);
        }

        if (gamepad1.b && Button.BTN_MINUS.canPress(timestamp)) {
            vslides.retract();
        }

        if (gamepad1.x && Button.BTN_MIN.canPress(timestamp)) {
            hslides.runToPosition(250);
        }

        if (gamepad1.y && Button.BTN_PLUS.canPress(timestamp)) {
            hslides.retract(-1f);
        }

        /*
        telemetry.addData("vswitch",vswitch.isTouch());
        telemetry.addData("vslides",vslides.getAveragedPosition());
        vslides.update();
        telemetry.update();


         */

        telemetry.addData("hslides",hslides.getCurrentPosition());
        telemetry.addData("vslides",vslides.getAveragedPosition());
        telemetry.update();
    }
}
