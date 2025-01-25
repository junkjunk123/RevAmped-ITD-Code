package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class IntakeFlipperServo extends HwServo {
    public enum IntakeFlipperState {
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES,
        WEBCAM_DETECTION
    }

    private IntakeFlipperState currentState = IntakeFlipperState.TRANSFER;

    public IntakeFlipperServo(HardwareMap hardwareMap, String id, IntakeFlipperState state) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(state);
        setInitialPosition(flipperStateToPosition(state));
    }

    public IntakeFlipperServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }

    public IntakeFlipperServo(HardwareMap hardwareMap, String id, IntakeFlipperState state, float position) throws IllegalArgumentException {
        super(hardwareMap, id, position);
        this.currentState = state;
    }

    public void setCurrentState(IntakeFlipperState state) {
        this.currentState = state;
        float set = flipperStateToPosition(state);

        if (set != -1f) {
            setPosition(set);
        }
    }

    public float flipperStateToPosition(IntakeFlipperState state) {
        if (state == IntakeFlipperState.TRANSFER) {
            return ITDConstants.INTAKE_FLIPPER_UP;
        } else if (state == IntakeFlipperState.INTAKE) {
            return ITDConstants.INTAKE_FLIPPER_COLLECT;
        } else if (state == IntakeFlipperState.EDGE_SAMPLES) {
            return ITDConstants.INTAKE_FLIPPER_EDGE_SAMPLES;
        } else if (state == IntakeFlipperState.WEBCAM_DETECTION){
            return ITDConstants.AUTO_WEBCAM_FLIPPER_POSITION;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(IntakeFlipperState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public IntakeFlipperState getCurrentState() {
        return currentState;
    }

    public static String intakeFlipperStateToString(IntakeFlipperState state) {
        return state.name();
    }

    public String intakeFlipperStateToString() {
        return intakeFlipperStateToString(currentState);
    }
}
