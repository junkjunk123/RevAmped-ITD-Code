package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwVoltageSensor;

public class IntakeFourbarArmServo extends HwServo {
    public enum IntakeArmState {
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES,
        MIDDLE
    }

    private IntakeArmState currentState = IntakeArmState.TRANSFER;
    private boolean reached = true;

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id, IntakeArmState state) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(state);
        setInitialPosition(fourbarBarStateToPosition(state));
    }

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id, IntakeArmState state, float position) throws IllegalArgumentException {
        super(hardwareMap, id, position);
        this.currentState = state;
    }

    public void setCurrentState(IntakeArmState state) {
        this.currentState = state;
        float set = fourbarBarStateToPosition(state);

        if (set != -1f) {
            setPosition(set);
        }
    }

    private float fourbarBarStateToPosition(IntakeArmState state) {
        if (state == IntakeArmState.TRANSFER) {
            return ITDConstants.INTAKE_ARM_UP;
        } else if (state == IntakeArmState.INTAKE) {
            return ITDConstants.INTAKE_ARM_COLLECT;
        } else if (state == IntakeArmState.EDGE_SAMPLES) {
            return ITDConstants.INTAKE_ARM_EDGE_SAMPLES;
        } else if (state == IntakeArmState.MIDDLE) {
            return ITDConstants.INTAKE_ARM_MIDDLE;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(IntakeArmState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public IntakeArmState getCurrentState() {
        return currentState;
    }

    public static String intakeTwobarStateToString(IntakeArmState state) {
        return state.name();
    }

    public String intakeTwobarStateToString() {
        return intakeTwobarStateToString(currentState);
    }
}
