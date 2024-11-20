package revAmped.components.ITDMechanisms.Intake;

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
        super(hardwareMap, id, starton, starton);
    }

    public DetectionColor getColor() {
        return getColor(false);
    }

    /**
     * @param update enter true if you aren't using ITDColorSensor.update() and ITDColorSensor.setRunning(true) (recommended for testers but not competition opmodes)
     * @return
     */



    public DetectionColor getColor(boolean update) {
        if (update) {
            setRunning(true);
            update();
        }

        return detectionColor;
    }

    public void update(boolean run) {
        if (run) {
            setRunning(true);
        }

        super.update();
        detectionColor = HSVToDetectionColor();
    }

    public void update() {
        update(false);
    }

    private DetectionColor HSVToDetectionColor() {
        float h = (float) getHSVValues().getH();

        if (h<10) {
            return DetectionColor.None;
        }

        //float distanceToRed = calculateDistance(h, s, v, 0, 1, 1);     // Red
        float distanceToRed = findDistanceHue(h, 21.45f);
        float distanceToYellow = findDistanceHue(h, 87f);
        float distanceToBlue = findDistanceHue(h, 226.5f);
        float distanceToSilver = findDistanceHue(h, 177f);
        //float distanceToYellow = calculateDistance(h, s, v, 60, 1, 1);  // Yellow
        //float distanceToBlue = calculateDistance(h, s, v, 240, 1, 1);   // Blue
        //float distanceToSilver = calculateDistance(h, s, v, 43, 0.14f, 0.69f); // Silver (HSV(43, 0.14, 0.69))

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

    public static DetectionColor HSVToDetectionColor(float h) {
        //float distanceToRed = calculateDistance(h, s, v, 0, 1, 1);     // Red
        float distanceToRed = findDistanceHue(h, 21.45f);
        float distanceToYellow = findDistanceHue(h, 87f);
        float distanceToBlue = findDistanceHue(h, 226.5f);
        float distanceToSilver = findDistanceHue(h, 177f);
        //float distanceToYellow = calculateDistance(h, s, v, 60, 1, 1);  // Yellow
        //float distanceToBlue = calculateDistance(h, s, v, 240, 1, 1);   // Blue
        //float distanceToSilver = calculateDistance(h, s, v, 43, 0.14f, 0.69f); // Silver (HSV(43, 0.14, 0.69))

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

    public void setRunning(boolean running) {
        setRunning(running,running);
    }

    public String detectionColorToString() {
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

    private float calculateDistance(float h1, float s1, float v1, float h2, float s2, float v2) {
        return (h1 - h2) * (h1 - h2) / 1296 + (s1 - s2) * (s1 - s2) + (v1 - v2) * (v1 - v2);
    }

    private static float findDistanceHue(float h1, float h2) {
        return Math.abs(h1-h2);
    }
}