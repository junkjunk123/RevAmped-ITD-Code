package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.util.RobotLog;

import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.Hardware.HwColorSensor;
import revAmped.components.ITDMechanisms.ITDRevAmpedGamepad;
import revAmped.components.ITDMechanisms.Intake.ITDColorSensor;
import revAmped.components.MathUtil.HSVValue;
import revAmped.components.MathUtil.RGBValue;

@TeleOp(name = "ColorSensorTester", group = "Test")
@Disabled
public class ColorSensorTest extends OpMode {
    private ColorSensor colorSensor;
    private ITDColorSensor revampedColorSensor;
    private RGBValue rawRGB;
    private RGBValue filteredRGB;
    private HSVValue rawHSV;
    private HSVValue filteredHSV;
    private ITDRevAmpedGamepad gamepad_1;

    @Override
    public void init() {
        ColorSensor colorSensor = null;
        try {
            colorSensor = hardwareMap.get(ColorSensor.class,"colorSensor");
        } catch (Exception e) {
            RobotLog.e("missing: webcam" + e.getMessage());
            telemetry.addLine("missing: webcam");
        }
        this.colorSensor = colorSensor;

        ITDColorSensor revampedColorSensor = null;
        try {
            revampedColorSensor = new ITDColorSensor(hardwareMap, "colorSensor", true);
        } catch (Exception e) {
            RobotLog.e("missing: webcam" + e.getMessage());
            telemetry.addLine("missing: webcam");
        }
        this.revampedColorSensor = revampedColorSensor;

        rawRGB = new RGBValue(0,0,0);
        rawHSV = new HSVValue(0,0,0);
        filteredHSV = new HSVValue(0,0,0);
        filteredRGB = new RGBValue(0,0,0);

        gamepad_1 = new ITDRevAmpedGamepad(gamepad1);
    }

    @Override
    public void loop() {
        revampedColorSensor.update();
        gamepad_1.update();

        rawRGB.setRGB(colorSensor.red(), colorSensor.green(), colorSensor.blue());
        rawHSV = rawRGB.toHSV();

        if (revampedColorSensor.isRunning()) {
            filteredRGB = revampedColorSensor.getRGBValues();
            filteredHSV = revampedColorSensor.getHSVValues();
        }

        if (gamepad_1.a.isPress()) {
            revampedColorSensor.setRunning(!revampedColorSensor.isRunning());
            telemetry.addData("running",revampedColorSensor.isRunning());
        }

        ITDColorSensor.DetectionColor color = revampedColorSensor.getColor();

        gamepad_1.sendGamepadSignals(color);

        telemetry.addData("Blue",colorSensor.blue());
        telemetry.addData("Raw RGB",rawRGB.toString());
        telemetry.addData("Filtered RGB",filteredRGB.toString());
        //telemetry.addData("Raw HSV",rawHSV.toString());
        telemetry.addData("Filtered HSV",filteredHSV.toString());
        telemetry.addData("Color",color);
        telemetry.update();
    }
}
