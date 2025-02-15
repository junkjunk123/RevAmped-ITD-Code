package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.Hardware.HwSwitch;

@TeleOp(name = "SlideCalibrater", group = "Test")
public class SlideCalibrate extends OpMode {
    vSlideMotor vslides;
    HwSwitch vswitch;
    long timestamp = 0;

    @Override
    public void init() {
        vslides = new vSlideMotor(this, hardwareMap, "vslideMotorBottom","vslideMotorTop", DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD);
        vswitch = new HwSwitch(hardwareMap, "vswitch",true, false);
        vslides.resetPosition();
    }

    @Override
    public void loop() {
        timestamp = System.currentTimeMillis();

        if (gamepad1.a && Button.BTN_START.canPress(timestamp)) {
            vslides.rightMotor.setTargetPosition(100);
            vslides.leftMotor.setTargetPosition(100);
            vslides.rightMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            vslides.leftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            vslides.rightMotor.setPower(1f);
            vslides.leftMotor.setPower(1f);
        }

        telemetry.addData("pos_bottom",vslides.leftMotor.getCurrentPosition());
        telemetry.addData("pos_top",vslides.rightMotor.getCurrentPosition());
        telemetry.addData("pos_averaged",vslides.getAveragedPosition());
        vslides.update();
        telemetry.update();
    }
}
