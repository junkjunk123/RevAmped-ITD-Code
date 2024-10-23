package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwColorSensor;
import revAmped.components.Hardware.HwDevice;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.MathUtil.HSVValue;

public class ITDColorSensor extends HwColorSensor {
    public enum DetectionColor {
        None,
        Blue,
        Yellow,
        Red;
    }

    private DetectionColor detectionColor = DetectionColor.None;

    public ITDColorSensor(HardwareMap hardwareMap, String id, boolean starton) {
        super(hardwareMap, id, starton);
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

    public void update() {
        super.update();
        detectionColor = HSVToDetectionColor();
    }

    private DetectionColor HSVToDetectionColor() {
        return null;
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
}