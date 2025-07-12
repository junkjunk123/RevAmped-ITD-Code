package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Tests;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Constants;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.HslideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.RobotRevAmpedDecodeOffSeason;

import revAmped.components.Hardware.HwSwitch;
import revAmped.components.Misc.OpModeType;
import revAmped.components.Misc.RevAmpedOpMode;

public class SlideCalibrater extends RevAmpedOpMode {
    private HslideMotor hslides;

    @Override
    public void RevAmpedInit() {
        hslides = new HslideMotor(hardwareMap, "hslides", Constants.HSLIDE_DIRECTION,
                new HwSwitch(hardwareMap, "hswitch", true, false));
    }

    @Override
    public void RevAmpedLoop() {
        telemetry.addData("hslidesCurrentPos", hslides.getCurrentPosition());
        telemetry.addData("hswitch",hslides.limitSwitch().isTouch());
    }

    @Override
    public void update() {
        hslides.update();
    }

    @Override
    public OpModeType getOpModeType() {
        return RobotRevAmpedDecodeOffSeason.OpModeType.TEST;
    }
}
