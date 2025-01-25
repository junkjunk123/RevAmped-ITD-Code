package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrain;

import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwServo;

public class PTOServo extends HwServo {
    public enum PTOState {
        ACTIVE,
        INACTIVE
    }
    private PTOState currentState = PTOState.INACTIVE;

    public PTOServo(HardwareMap hardwareMap, String id, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
    }

    public PTOState getCurrentState() {
        return currentState;
    }
}
