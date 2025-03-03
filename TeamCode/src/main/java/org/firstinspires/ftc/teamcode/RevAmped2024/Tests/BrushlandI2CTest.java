package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;

import revAmped.components.MathUtil.HSVValue;
import revAmped.components.MathUtil.RGBValue;

@Config
@TeleOp(name = "BrushlandI2CTest", group = "Test")
//@Disabled
public class BrushlandI2CTest extends OpMode {
    private ColorSensor colorSensor;
    public static double redMin = 290, redMax = 340, red1Min = 10, red1Max = 40;
    public static double yellowMin = 60, yellowMax = 80;
    public static double blueMin = 200, blueMax = 240;

    @Override
    public void init() {
        ColorSensor colorSensor = null;
        try {
            colorSensor = hardwareMap.get(ColorSensor.class,"Color");
        } catch (Exception e) {
            RobotLog.e("missing: color" + e.getMessage());
            telemetry.addLine("missing: color");
        }
        this.colorSensor = colorSensor;
    }

    @Override
    public void loop() {
        double hue = new RGBValue(((NormalizedColorSensor) colorSensor).getNormalizedColors()).toHSV().getH();
        boolean red = (hue >= redMin && hue <= redMax) || (hue >= red1Min && hue <= red1Max);
        boolean blue = hue >= blueMin && hue <= blueMax;
        boolean yellow = hue >= yellowMin && hue <= yellowMax;

        telemetry.addData("hue",hue);
        telemetry.addData("red",red);
        telemetry.addData("blue",blue);
        telemetry.addData("yellow",yellow);
        telemetry.update();
    }
}
