package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Constants;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.HslideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Robot;

import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.Misc.OpModeType;
import revAmped.components.Misc.RevAmpedOpMode;
import revAmped.components.Misc.RevAmpedTestOpMode;

@TeleOp(name = "SlideCalibrater", group = "Test")
public class SlideCalibrater extends RevAmpedTestOpMode {
    private HwSlide hslides;
    //private HwSwitch hwSwitch;
    private RevAmpedGamepad gamepad_1;

    @Override
    public void RevAmpedInit() {

    }

    @Override
    public void RevAmpedLoop() {
        if (gamepad_1.a.isPress()) {
            hslides.runToPosition(Constants.HSLIDE_MAX_EXTENSION);
        }

        telemetry.addData("hslidesCurrentPos", hslides.getCurrentPosition());
        //telemetry.addData("hswitch",hwSwitch.isTouch());
    }

    @Override
    public void update() {
        gamepad_1.update();
        //hwSwitch.update();
        hslides.update();
        telemetry.update();
    }

    @Override
    public OpModeType getOpModeType() {
        return Robot.OpModeType.TEST;
    }

    @Override
    public void initialize(RevAmpedOpMode op) {
        gamepad_1 = new RevAmpedGamepad(op.gamepad1);
        //hwSwitch = new HwSwitch(hardwareMap, "hswitch", true, false);
        hslides = new HwSlide(op.hardwareMap, "hslides", Constants.HSLIDE_DIRECTION);
    }
}
