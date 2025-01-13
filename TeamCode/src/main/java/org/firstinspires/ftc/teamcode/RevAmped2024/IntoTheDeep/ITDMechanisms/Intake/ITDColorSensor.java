package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import static revAmped.components.MathUtil.HSVValue.findDistanceHue;

import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwColorSensor;

public class ITDColorSensor extends HwColorSensor {
    public enum DetectionColor {
        None,
        Blue,
        Yellow,
        Red
    }

    private DetectionColor detectionColor = DetectionColor.None;

    public ITDColorSensor(HardwareMap hardwareMap, String id) {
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
        if (Math.abs(h) < 10) {
            return DetectionColor.None;
        }

        if (Math.abs(h - 360) < 10) {
            return DetectionColor.None;
        }

        float distanceToRed = Math.min(findDistanceHue(h, 320), findDistanceHue(h, 22f));
        float distanceToYellow = findDistanceHue(h, 83f);
        float distanceToBlue = findDistanceHue(h, 220f);
        float distanceToNone = findDistanceHue(h, 177f);

        if (distanceToRed <= distanceToYellow && distanceToRed <= distanceToBlue && distanceToRed <= distanceToNone) {
            return DetectionColor.Red;
        } else if (distanceToYellow <= distanceToRed && distanceToYellow <= distanceToBlue && distanceToYellow <= distanceToNone) {
            return DetectionColor.Yellow;
        } else if (distanceToBlue <= distanceToRed && distanceToBlue <= distanceToYellow && distanceToBlue <= distanceToNone) {
            return DetectionColor.Blue;
        } else {
            return DetectionColor.None;
        }
    }

    public String detectionColorToString() {
        return detectionColorToString(getColor());
    }

    public static String detectionColorToString(DetectionColor detectionColor) {
        if (detectionColor == DetectionColor.Red) {
            return "Red";
        } else if (detectionColor == DetectionColor.Blue) {
            return "Blue";
        } else if (detectionColor == DetectionColor.Yellow) {
            return "Yellow";
        } else {
            return "None";
        }
    }
}