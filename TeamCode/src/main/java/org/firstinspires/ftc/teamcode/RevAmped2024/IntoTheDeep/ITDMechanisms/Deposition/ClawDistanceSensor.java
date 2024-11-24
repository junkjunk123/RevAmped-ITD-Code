package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwLidarSensor;

public class ClawDistanceSensor extends HwLidarSensor {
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