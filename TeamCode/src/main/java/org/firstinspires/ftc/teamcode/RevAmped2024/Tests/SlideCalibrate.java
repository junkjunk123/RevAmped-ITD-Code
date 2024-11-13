package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.roadrunner.util.Encoder;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.ITDMechanisms.Deposition.vSlideMotor;

@TeleOp(name = "SlideCalibrater", group = "Test")
public class SlideCalibrate extends OpMode {
    vSlideMotor vslides;

    @Override
    public void init() {
        vslides = new vSlideMotor(this, hardwareMap, "vslideMotorBottom","vslideMotorTop", DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD);
        vslides.resetPosition();
    }

    @Override
    public void loop() {
        vslides.runToPosition(ITDConstants.HSLIDES_MAX);

        telemetry.addData("pos_bottom",vslides.bottomMotor.getCurrentPosition());
        telemetry.addData("pos_top",vslides.topMotor.getCurrentPosition());
        telemetry.addData("pos_averaged",vslides.getAveragedPosition());
        telemetry.update();
    }
}
