package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;

import revAmped.components.MathUtil.RGBValue;

@Config
@TeleOp(name = "BrushlandI2CTest", group = "Test")
//@Disabled
public class BrushlandI2CTest extends OpMode {
    private ColorSensor colorSensor;
    private ColorSensor colorSensor2;
    public static double redMin = 290, redMax = 340, red1Min = 10, red1Max = 40;
    public static double yellowMin = 55, yellowMax = 110;
    public static double blueMin = 185, blueMax = 210;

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

        ColorSensor colorSensor2 = null;
        try {
            colorSensor2 = hardwareMap.get(ColorSensor.class,"Color2");
        } catch (Exception e) {
            RobotLog.e("missing: color2" + e.getMessage());
            telemetry.addLine("missing: color2");
        }
        this.colorSensor2 = colorSensor2;
    }

    @Override
    public void loop() {
        double hue = new RGBValue(((NormalizedColorSensor) colorSensor).getNormalizedColors()).toHSV().getH();
        boolean red = (hue >= redMin && hue <= redMax) || (hue >= red1Min && hue <= red1Max);
        boolean blue = hue >= blueMin && hue <= blueMax;
        boolean yellow = hue >= yellowMin && hue <= yellowMax;

        double hue2 = new RGBValue(((NormalizedColorSensor) colorSensor2).getNormalizedColors()).toHSV().getH();
        boolean red2 = (hue2 >= redMin && hue2 <= redMax) || (hue2 >= red1Min && hue2 <= red1Max);
        boolean blue2 = hue2 >= blueMin && hue2 <= blueMax;
        boolean yellow2 = hue2 >= yellowMin && hue2 <= yellowMax;

        telemetry.addData("color",updateColor());
        telemetry.addData("hue",hue + 11);
        telemetry.addData("red",red);
        telemetry.addData("blue",blue);
        telemetry.addData("yellow",yellow);
        telemetry.addData("hue2",hue2 -11);
        telemetry.addData("red2",red2);
        telemetry.addData("blue2",blue2);
        telemetry.addData("yellow2",yellow2);
        telemetry.update();
    }

    public ITDColorSensor.DetectionColor getPrimaryColor() {
        double hue = new RGBValue(((NormalizedColorSensor) colorSensor).getNormalizedColors()).toHSV().getH() + 11; //scale to 163 at normal
        boolean red = (hue >= redMin && hue <= redMax) || (hue >= red1Min && hue <= red1Max);
        boolean blue = hue >= blueMin && hue <= blueMax;
        boolean yellow = hue >= yellowMin && hue <= yellowMax;

        if (red) {
            return ITDColorSensor.DetectionColor.Red;
        } else if (blue) {
            return ITDColorSensor.DetectionColor.Blue;
        } else if (yellow) {
            return ITDColorSensor.DetectionColor.Yellow;
        } else {
            return ITDColorSensor.DetectionColor.None;
        }
    }

    public ITDColorSensor.DetectionColor getSecondaryColor() {
        double hue2 = new RGBValue(((NormalizedColorSensor) colorSensor2).getNormalizedColors()).toHSV().getH() - 11;
        boolean red2 = (hue2 >= redMin && hue2 <= redMax) || (hue2 >= red1Min && hue2 <= red1Max);
        boolean blue2 = hue2 >= blueMin && hue2 <= blueMax;
        boolean yellow2 = hue2 >= yellowMin && hue2 <= yellowMax;

        if (red2) {
            return ITDColorSensor.DetectionColor.Red;
        } else if (blue2) {
            return ITDColorSensor.DetectionColor.Blue;
        } else if (yellow2) {
            return ITDColorSensor.DetectionColor.Yellow;
        } else {
            return ITDColorSensor.DetectionColor.None;
        }
    }

    public ITDColorSensor.DetectionColor updateColor() {
        ITDColorSensor.DetectionColor primaryColor = getPrimaryColor();
        ITDColorSensor.DetectionColor secondaryColor = getSecondaryColor();

        if (primaryColor == ITDColorSensor.DetectionColor.Red || secondaryColor == ITDColorSensor.DetectionColor.Red) {
            return ITDColorSensor.DetectionColor.Red;
        }

        if (primaryColor == ITDColorSensor.DetectionColor.Blue || secondaryColor == ITDColorSensor.DetectionColor.Blue) {
            return ITDColorSensor.DetectionColor.Blue;
        }

        if (primaryColor == ITDColorSensor.DetectionColor.Yellow && secondaryColor == ITDColorSensor.DetectionColor.Yellow) {
            return ITDColorSensor.DetectionColor.Yellow;
        }

        return ITDColorSensor.DetectionColor.None;
    }
}
