package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;

public class PTOServo extends HwServo2 {
    public enum PTOState implements ServoState{
        ACTIVE,
        INACTIVE;

        @Override
        public float getPosition() {
            if (this == PTOState.ACTIVE) {
                return ITDConstants.PTO_ACTIVE;
            } else if (this == PTOState.INACTIVE) {
                return ITDConstants.PTO_INACTIVE;
            } else {
                return -1f;
            }
        }
    }

    public PTOServo(HardwareMap hardwareMap, String id, boolean setPosition, PTOState state) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, state);
    }

    public PTOServo(HardwareMap hardwareMap, String id, float setPosition, PTOState state) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, state);
    }

    public PTOState getCurrentState() {
        return (PTOState) super.getCurrentState();
    }

    public void setCurrentState(PTOState currentState) {
        super.setCurrentState(currentState);
    }

    public void setCurrentState(PTOState currentState, float pos) {
        super.setCurrentState(currentState, pos);
    }

    public void activate() {
        setCurrentState(PTOState.ACTIVE);
    }

    public void stop() {
        setCurrentState(PTOState.INACTIVE);
    }

    public void toggle() {
        if (currentState == PTOState.ACTIVE) {
            setCurrentState(PTOState.INACTIVE);
        } else if (currentState == PTOState.INACTIVE) {
            setCurrentState(PTOState.ACTIVE);
        }
    }

    @NonNull
    @Override
    public String toString() {
        return "PTOServo";
    }
}
