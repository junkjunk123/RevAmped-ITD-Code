package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class IntakeFourbarServo extends HwServo {
    public enum IntakeFourbarState {
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES,
    }

    private IntakeFourbarState currentState = IntakeFourbarState.TRANSFER;

    public IntakeFourbarServo(HardwareMap hardwareMap, String id, IntakeFourbarState state) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(state);
        setInitialPosition(FourbarStateToPosition(state));
    }

    public IntakeFourbarServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }

    public IntakeFourbarServo(HardwareMap hardwareMap, String id, IntakeFourbarState state, float position) throws IllegalArgumentException {
        super(hardwareMap, id, position);
        this.currentState = state;
    }

    public void setCurrentState(IntakeFourbarState state) {
        this.currentState = state;
        float set = FourbarStateToPosition(state);

        if (set != -1f) {
            setPosition(set);
        }
    }

    public float FourbarStateToPosition(IntakeFourbarState state) {
        if (state == IntakeFourbarState.TRANSFER) {
            return ITDConstants.INTAKE_FOURBAR_UP;
        } else if (state == IntakeFourbarState.INTAKE) {
            return ITDConstants.INTAKE_FOURBAR_COLLECT;
        } else if (state == IntakeFourbarState.EDGE_SAMPLES) {
            return ITDConstants.INTAKE_FOURBAR_EDGE_SAMPLES;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(IntakeFourbarState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public IntakeFourbarState getCurrentState() {
        return currentState;
    }

    public static String intakeFourbarStateToString(IntakeFourbarState state) {
        return state.name();
    }

    public String intakeFourbarStateToString() {
        return intakeFourbarStateToString(currentState);
    }
}
