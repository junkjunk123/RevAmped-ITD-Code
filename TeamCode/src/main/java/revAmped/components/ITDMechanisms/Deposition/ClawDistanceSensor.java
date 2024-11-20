package revAmped.components.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwLidarSensor2;

public class ClawDistanceSensor extends HwLidarSensor2 {
    public ClawDistanceSensor(HardwareMap hardwareMap, String id) {
        super(hardwareMap, id);
    }

    public boolean canGrabSample() {
        if (getDistance() <= ITDConstants.HAS_SAMPLE_THRESHOLD) {
            return true;
        }

        return false;
    }
}