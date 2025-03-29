package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;

import revAmped.components.MathUtil.RGBValue;

@TeleOp(name = "SensorBrushlandColorAnalog", group = "Test")
public class AnalogBrunchlandColorSensorTest extends OpMode {
    private AnalogInput pin0;
    private AnalogInput pin1;
    public static double redMin = 320, redMax = 345, red1Min = 10, red1Max = 40;
    public static double yellowMin = 60, yellowMax = 80;
    public static double blueMin = 200, blueMax = 240;

    @Override
    public void init() {
        pin0 = hardwareMap.get(AnalogInput.class, "pin0Analog");
        pin1 = hardwareMap.get(AnalogInput.class, "pin1Analog");
    }

    @Override
    public void loop() {
        double hue = pin0.getVoltage() * 3.3 / 360;
        boolean red = (hue >= redMin && hue <= redMax) || (hue >= red1Min && hue <= red1Max);
        boolean blue = hue >= blueMin && hue <= blueMax;
        boolean yellow = hue >= yellowMin && hue <= yellowMax;

        telemetry.addData("Hue",pin0.getVoltage() / 3.3 * 360);
        telemetry.addData("Hue1",pin1.getVoltage() / 3.3 * 360);
        telemetry.addData("red",red);
        telemetry.addData("blue",blue);
        telemetry.addData("yellow",yellow);
        telemetry.update();
    }
}
