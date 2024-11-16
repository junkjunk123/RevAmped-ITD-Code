package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.roadrunner.util.Encoder;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.Hardware.HwSwitch2;
import revAmped.components.ITDMechanisms.Deposition.vSlideMotor;

@TeleOp(name = "SlideCalibrater", group = "Test")
public class SlideCalibrate extends OpMode {
    vSlideMotor vslides;
    HwSwitch2 vswitch;
    long timestamp = 0;

    @Override
    public void init() {
        vslides = new vSlideMotor(this, hardwareMap, "vslideMotorBottom","vslideMotorTop", DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD);
        vswitch = new HwSwitch2(hardwareMap, "vswitch",true, false);
        vslides.resetPosition();
    }

    @Override
    public void loop() {
        timestamp = System.currentTimeMillis();

        if (gamepad1.a && Button.BTN_START.canPress(timestamp)) {
            vslides.topMotor.setTargetPosition(100);
            vslides.bottomMotor.setTargetPosition(100);
            vslides.topMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            vslides.bottomMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            vslides.topMotor.setPower(1f);
            vslides.bottomMotor.setPower(1f);
        }

        telemetry.addData("pos_bottom",vslides.bottomMotor.getCurrentPosition());
        telemetry.addData("pos_top",vslides.topMotor.getCurrentPosition());
        telemetry.addData("pos_averaged",vslides.getAveragedPosition());
        vslides.update(vswitch);
        telemetry.update();
    }
}
