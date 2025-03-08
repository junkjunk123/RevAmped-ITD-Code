package revAmped.components.Hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import revAmped.util.ColorRangeFinder;

@Config
@TeleOp
public class ConfigureColorRangeFinder extends LinearOpMode {
    public static int brightness = 20;
    public static boolean analog = false;
    public static boolean secondary = false;

    @Override
    public void runOpMode() throws InterruptedException {
        ColorRangeFinder crf;
        if (secondary) {
            crf = new ColorRangeFinder(hardwareMap.get(RevColorSensorV3.class, "Color2"));
        } else {
            crf = new ColorRangeFinder(hardwareMap.get(RevColorSensorV3.class, "Color"));
        }

        /*
        Using this example configuration, you can detect all three sample colors based on which pin is reading true:
        both      --> yellow
        only pin0 --> blue
        only pin1 --> red
        neither   --> no object
         */

        if (!analog) {
            crf.setPin0Digital(ColorRangeFinder.DigitalMode.HSV, 185 / 360.0 * 255, 210 / 360.0 * 255); // blue
            crf.setPin0Digital(ColorRangeFinder.DigitalMode.HSV, 55 / 360.0 * 255, 110 / 360.0 * 255); // yellow
            crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 10 / 360.0 * 255, 40 / 360.0 * 255); //red
            crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 290 / 360.0 * 255, 340 / 360.0 * 255);
            crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 55 / 360.0 * 255, 110 / 360.0 * 255); //yellow
            crf.setLedBrightness(brightness);
            crf.setPin0DigitalMaxDistance(ColorRangeFinder.DigitalMode.HSV, 20);
            crf.setPin1DigitalMaxDistance(ColorRangeFinder.DigitalMode.HSV, 20);
        }

        if (analog) {
            crf.setPin0Analog(ColorRangeFinder.AnalogMode.HSV);
            crf.setPin0InvertHue();
            crf.setLedBrightness(brightness);
        }

        waitForStart();
        stop();
    }
}