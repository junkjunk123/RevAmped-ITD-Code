package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.roadrunner.util.Encoder;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.ITDMechanisms.Deposition.vSlideMotor;

@TeleOp(name = "SlideCalibrater", group = "Test")
public class SlideCalibrate extends OpMode {
    vSlideMotor vslides;
    HwSwitch limitSwitch;

    @Override
    public void init() {
        vslides = new vSlideMotor(this, hardwareMap, "slides","slides1", DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD);
        limitSwitch = new HwSwitch(hardwareMap, "hswitch",true);
        vslides.resetPosition();
    }

    @Override
    public void loop() {
        telemetry.addData("pos_bottom",vslides.bottomMotor.getCurrentPosition());
        telemetry.addData("pos_top",vslides.topMotor.getCurrentPosition());
        telemetry.addData("pos_averaged",vslides.getAveragedPosition());
        telemetry.addData("hswitch",limitSwitch.isTouch());
        telemetry.update();
    }
}
