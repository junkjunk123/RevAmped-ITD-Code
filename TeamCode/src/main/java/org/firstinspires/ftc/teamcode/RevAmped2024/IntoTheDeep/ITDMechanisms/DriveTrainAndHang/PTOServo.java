package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class PTOServo extends HwServo {
    public enum PTOState {
        ACTIVE,
        INACTIVE
    }
    private PTOState currentState = PTOState.INACTIVE;

    public PTOServo(HardwareMap hardwareMap, String id, PTOState state) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(state);
        setInitialPosition(getPosition());
    }

    public PTOServo(HardwareMap hardwareMap, String id) {
        super(hardwareMap, id);
    }

    public PTOState getCurrentState() {
        return currentState;
    }

    public void setCurrentState(PTOState currentState) {
        this.currentState = currentState;
        float set = PTOStateToPosition(currentState);

        if (set != -1f) {
            setPosition(set);
        }
    }

    public void setCurrentState(PTOState currentState, float pos) {
        this.currentState = currentState;
        setPosition(pos);
    }

    private float PTOStateToPosition(PTOState state) {
        if (state == PTOState.ACTIVE) {
            return ITDConstants.PTO_ACTIVE;
        } else if (state == PTOState.INACTIVE) {
            return ITDConstants.PTO_INACTIVE;
        } else {
            return -1f;
        }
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
