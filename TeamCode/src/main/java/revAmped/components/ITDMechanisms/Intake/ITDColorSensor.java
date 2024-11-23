package revAmped.components.ITDMechanisms.Intake;

import static revAmped.components.MathUtil.HSVValue.findDistanceHue;

import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwColorSensor;
import revAmped.components.Hardware.HwDevice;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.MathUtil.HSVValue;
import revAmped.components.MathUtil.RGBValue;

public class ITDColorSensor extends HwColorSensor {
    public enum DetectionColor {
        None,
        Blue,
        Yellow,
        Red;
    }

    private DetectionColor detectionColor = DetectionColor.None;

    public ITDColorSensor(HardwareMap hardwareMap, String id, boolean starton) {
        super(hardwareMap, id);
    }

    @Override
    public void update() {
        super.update();
        detectionColor = null;
    }

    public DetectionColor getColor() {
        if (detectionColor == null) {
            detectionColor = HSVToDetectionColor();
        }

        return detectionColor;
    }

    private DetectionColor HSVToDetectionColor() {
        return HSVToDetectionColor((float) getHSVValues().getH());
    }

    public static DetectionColor HSVToDetectionColor(float h) {
        if (h < 10) {
            return DetectionColor.None;
        }

        float distanceToRed = findDistanceHue(h, 21.45f);
        float distanceToYellow = findDistanceHue(h, 87f);
        float distanceToBlue = findDistanceHue(h, 226.5f);
        float distanceToSilver = findDistanceHue(h, 177f);

        if (distanceToRed <= distanceToYellow && distanceToRed <= distanceToBlue && distanceToRed <= distanceToSilver) {
            return DetectionColor.Red;
        } else if (distanceToYellow <= distanceToRed && distanceToYellow <= distanceToBlue && distanceToYellow <= distanceToSilver) {
            return DetectionColor.Yellow;
        } else if (distanceToBlue <= distanceToRed && distanceToBlue <= distanceToYellow && distanceToBlue <= distanceToSilver) {
            return DetectionColor.Blue;
        } else {
            return DetectionColor.None;
        }
    }

    public String detectionColorToString() {
        return detectionColorToString(detectionColor);
    }

    public static String detectionColorToString(DetectionColor detectionColor) {
        if (detectionColor == DetectionColor.Red) {
            return "Red";
        } else if (detectionColor == DetectionColor.Blue){
            return "Blue";
        } else if (detectionColor == DetectionColor.Yellow) {
            return "Yellow";
        } else {
            return "None";
        }
    }
}