package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwColorSensor;
import revAmped.components.Hardware.HwDevice;
import revAmped.components.ITDMechanisms.RobotRevampedITD;

public class ITDColorSensor extends HwColorSensor {
    public enum DetectionColor {
        None,
        Blue,
        Yellow,
        Red;
    }

    public ITDColorSensor(HardwareMap hardwareMap, String id, boolean starton) {
        super(hardwareMap, id, starton);
    }

    public DetectionColor getColor() {
        return null;
    }
}
