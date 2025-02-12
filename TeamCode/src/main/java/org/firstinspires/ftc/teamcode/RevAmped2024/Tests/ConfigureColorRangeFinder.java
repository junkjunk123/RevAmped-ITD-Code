package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.pedropathing.util.Constants;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.apache.commons.math3.analysis.function.Constant;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;

import revAmped.util.ColorRangeFinder;


@TeleOp
public class ConfigureColorRangeFinder extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        ColorRangeFinder crf =
                new ColorRangeFinder(hardwareMap.get(RevColorSensorV3.class, "Color"));

        /*
        Using this example configuration, you can detect all three sample colors based on which pin is reading true:
        both      --> yellow
        only pin0 --> blue
        only pin1 --> red
        neither   --> no object


         */
        crf.setPin0Digital(ColorRangeFinder.DigitalMode.HSV, 205 / 360.0 * 255, 250 / 360.0 * 255); // blue
        crf.setPin0Digital(ColorRangeFinder.DigitalMode.HSV, 55 / 360.0 * 255, 100 / 360.0 * 255); // yellow
        crf.setPin0DigitalMaxDistance(ColorRangeFinder.DigitalMode.HSV, 50);
        crf.setPin1DigitalMaxDistance(ColorRangeFinder.DigitalMode.HSV, 50);
        crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 5 / 360.0 * 255, 50 / 360.0 * 255); //red
        crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 320 / 360.0 * 255, 357 / 360.0 * 255);
        crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 55 / 360.0 * 255, 100 / 360.0 * 255); //yellow

        crf.setLedBrightness(25);

        //crf.setPin0Analog(ColorRangeFinder.AnalogMode.HSV);
        //crf.setPin0InvertHue();

        waitForStart();
        stop();
    }
}