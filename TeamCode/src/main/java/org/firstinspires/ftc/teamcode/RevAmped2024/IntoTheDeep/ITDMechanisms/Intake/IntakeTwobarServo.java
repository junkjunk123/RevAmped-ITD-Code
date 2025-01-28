package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class IntakeTwobarServo extends HwServo {
    public enum IntakeTwobarState {
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES,
    }

    private IntakeTwobarState currentState = IntakeTwobarState.TRANSFER;

    public IntakeTwobarServo(HardwareMap hardwareMap, String id, IntakeTwobarState state) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(state);
        setInitialPosition(twoBarStateToPosition(state));
    }

    public IntakeTwobarServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }

    public IntakeTwobarServo(HardwareMap hardwareMap, String id, IntakeTwobarState state, float position) throws IllegalArgumentException {
        super(hardwareMap, id, position);
        this.currentState = state;
    }

    public void setCurrentState(IntakeTwobarState state) {
        this.currentState = state;
        float set = twoBarStateToPosition(state);

        if (set != -1f) {
            setPosition(set);
        }
    }

    public float twoBarStateToPosition(IntakeTwobarState state) {
        if (state == IntakeTwobarState.TRANSFER) {
            return ITDConstants.INTAKE_TWOBAR_UP;
        } else if (state == IntakeTwobarState.INTAKE) {
            return ITDConstants.INTAKE_TWOBAR_COLLECT;
        } else if (state == IntakeTwobarState.EDGE_SAMPLES) {
            return ITDConstants.INTAKE_TWOBAR_EDGE_SAMPLES;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(IntakeTwobarState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public IntakeTwobarState getCurrentState() {
        return currentState;
    }

    public static String intakeTwobarStateToString(IntakeTwobarState state) {
        return state.name();
    }

    public String intakeTwobarStateToString() {
        return intakeTwobarStateToString(currentState);
    }
}
