package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwColorSensor;
import revAmped.components.Hardware.HwDevice;
import revAmped.components.ITDMechanisms.RobotRevampedITD;

public class ITDColorSensor extends HwColorSensor {
    public ITDColorSensor(HardwareMap hardwareMap, String id, boolean starton) {
        super(hardwareMap, id, starton);
    }

    public RobotRevampedITD.AllianceColor getColor() {
        return null;
    }
}
