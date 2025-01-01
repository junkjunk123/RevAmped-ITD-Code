package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;
import revAmped.components.MathUtil.HSVValue;
import revAmped.components.MathUtil.RGBValue;

@TeleOp(name = "ColorSensorTester", group = "Test")
//@Disabled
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
            revampedColorSensor = new ITDColorSensor(hardwareMap, "colorSensor");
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

        filteredRGB = revampedColorSensor.getRGBValues();
        filteredHSV = revampedColorSensor.getHSVValues();

        ITDColorSensor.DetectionColor color = revampedColorSensor.getColor();

        gamepad_1.sendGamepadSignals(color);

        telemetry.addData("Raw RGB",rawRGB.toString());
        telemetry.addData("Filtered RGB",filteredRGB.toString());
        //telemetry.addData("Raw HSV",rawHSV.toString());
        telemetry.addData("Filtered HSV",filteredHSV.toString());
        telemetry.addData("Color",color);
        telemetry.update();
    }
}
