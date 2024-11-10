package revAmped.components.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwLidarSensor2;

public class ClawDistanceSensor extends HwLidarSensor2 {
    public ClawDistanceSensor(HardwareMap hardwareMap, String id) {
        super(hardwareMap, id);
    }

    public boolean canGrabSample() {
        return false;
    }
}