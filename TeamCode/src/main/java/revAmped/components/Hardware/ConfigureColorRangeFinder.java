package revAmped.components.Hardware;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import revAmped.util.ColorRangeFinder;

@Config
@TeleOp
public class ConfigureColorRangeFinder extends LinearOpMode {
    public static int brightness = 13;
    public static boolean analog = false;

    @Override
    public void runOpMode() throws InterruptedException {
        ColorRangeFinder crf = new ColorRangeFinder(hardwareMap.get(RevColorSensorV3.class, "Color"));

        /*
        Using this example configuration, you can detect all three sample colors based on which pin is reading true:
        both      --> yellow
        only pin0 --> blue
        only pin1 --> red
        neither   --> no object
         */

        if (!analog) {
            crf.setPin0Digital(ColorRangeFinder.DigitalMode.HSV, 210 / 360.0 * 255, 225 / 360.0 * 255); // blue
            crf.setPin0Digital(ColorRangeFinder.DigitalMode.HSV, 65 / 360.0 * 255, 80 / 360.0 * 255); // yellow
            crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 10 / 360.0 * 255, 25 / 360.0 * 255); //red
            crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 315 / 360.0 * 255, 350 / 360.0 * 255);
            crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 65 / 360.0 * 255, 80 / 360.0 * 255); //yellow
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