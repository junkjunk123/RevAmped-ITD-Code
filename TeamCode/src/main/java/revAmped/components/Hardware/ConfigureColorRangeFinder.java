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
    public static boolean secondary = false;
    public static int offset = 0;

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

        crf.setPin0Digital(ColorRangeFinder.DigitalMode.HSV, 185 + offset, 210 + offset); // blue
        crf.setPin0Digital(ColorRangeFinder.DigitalMode.HSV, 55 + offset, 110 + offset); // yellow
        crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 10 + offset, 40 + offset); //red
        crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 235 + offset, 242 + offset);
        crf.setPin1Digital(ColorRangeFinder.DigitalMode.HSV, 55 + offset, 110 + offset); //yellow
        crf.setPin0DigitalMaxDistance(ColorRangeFinder.DigitalMode.HSV, 20);
        crf.setPin1DigitalMaxDistance(ColorRangeFinder.DigitalMode.HSV, 20);
        crf.setLedBrightness(brightness);

        waitForStart();
        stop();
    }
}