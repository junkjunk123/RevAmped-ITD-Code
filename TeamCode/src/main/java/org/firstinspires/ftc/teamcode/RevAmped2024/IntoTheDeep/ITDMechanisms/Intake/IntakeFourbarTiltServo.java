package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class IntakeFourbarTiltServo extends HwServo {
    public enum IntakeTiltState {
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES,
        MIDDLE
    }

    private IntakeTiltState currentState = IntakeTiltState.TRANSFER;

    public IntakeFourbarTiltServo(HardwareMap hardwareMap, String id, IntakeTiltState state) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(state);
        setInitialPosition(fourbarStateToPosition(state));
    }

    public IntakeFourbarTiltServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }

    public IntakeFourbarTiltServo(HardwareMap hardwareMap, String id, IntakeTiltState state, float position) throws IllegalArgumentException {
        super(hardwareMap, id, position);
        this.currentState = state;
    }

    public void setCurrentState(IntakeTiltState state) {
        this.currentState = state;
        float set = fourbarStateToPosition(state);

        if (set != -1f) {
            setPosition(set);
        }
    }

    private float fourbarStateToPosition(IntakeTiltState state) {
        if (state == IntakeTiltState.TRANSFER) {
            return ITDConstants.INTAKE_TILT_UP;
        } else if (state == IntakeTiltState.INTAKE) {
            return ITDConstants.INTAKE_TILT_COLLECT;
        } else if (state == IntakeTiltState.EDGE_SAMPLES) {
            return ITDConstants.INTAKE_TILT_EDGE_SAMPLES;
        } else if (state == IntakeTiltState.MIDDLE) {
            return ITDConstants.INTAKE_TILT_MIDDLE;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(IntakeTiltState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public void autoPreloadIntake() {
        setCurrentState(IntakeTiltState.INTAKE, ITDConstants.INTAKE_TILT_AUTO_PRELOAD);
    }

    public IntakeTiltState getCurrentState() {
        return currentState;
    }

    public static String intakeFourbarStateToString(IntakeTiltState state) {
        return state.name();
    }

    public String intakeFourbarStateToString() {
        return intakeFourbarStateToString(currentState);
    }

    @NonNull
    @Override
    public String toString() {
        return "IntakeTilt";
    }
}
