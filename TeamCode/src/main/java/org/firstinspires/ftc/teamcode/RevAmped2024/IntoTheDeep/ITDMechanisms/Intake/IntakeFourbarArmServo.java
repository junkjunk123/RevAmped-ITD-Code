package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.util.Arrays;
import java.util.HashMap;

import revAmped.components.Hardware.HwAnalogEncoder;
import revAmped.components.Hardware.HwServo;

public class IntakeFourbarArmServo extends HwServo {
    public enum IntakeArmState {
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES,
        MIDDLE
    }

    public enum IntakeVoltageState {
        TRANSFER,
        PAST_MIDDLE_UP;

        public boolean reached(double voltage) {
            if (this == TRANSFER) {
                return voltage < ITDConstants.VOLTAGE_INTAKE_ARM_TRANSFER;
            } else {
                return voltage < ITDConstants.INTAKE_ARM_MIDDLE;
            }
        }

        public IntakeArmState[] getState() {
            if (this == TRANSFER) {
                return new IntakeArmState[] {IntakeArmState.TRANSFER};
            } else {
                return new IntakeArmState[] {IntakeArmState.TRANSFER, IntakeArmState.MIDDLE};
            }
        }
    }

    private IntakeArmState currentState = IntakeArmState.TRANSFER;
    private HashMap<IntakeVoltageState, Boolean> reachedMap = new HashMap<>();
    private boolean atTransfer = true;
    private HwAnalogEncoder intakeArmVoltage;

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id, IntakeArmState state, HwAnalogEncoder analogEncoder) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(state);
        setInitialPosition(fourBarStateToPosition(state));
        intakeArmVoltage = analogEncoder;
        initReachedMap();
    }

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id, HwAnalogEncoder analogEncoder) throws IllegalArgumentException {
        super(hardwareMap, id);
        intakeArmVoltage = analogEncoder;
        initReachedMap();
    }

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id, IntakeArmState state, float position, HwAnalogEncoder analogEncoder) throws IllegalArgumentException {
        super(hardwareMap, id, position);
        this.currentState = state;
        intakeArmVoltage = analogEncoder;
        initReachedMap();
    }

    public void setCurrentState(IntakeArmState state) {
        this.currentState = state;
        float set = fourBarStateToPosition(state);

        if (set != -1f) {
            if (state != IntakeArmState.TRANSFER) {
                atTransfer = false;
            }

            setPosition(set);
        }
    }

    private float fourBarStateToPosition(IntakeArmState state) {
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

        if (currentState != IntakeArmState.TRANSFER) {
            atTransfer = false;
        }
    }

    public IntakeArmState getCurrentState() {
        return currentState;
    }

    public boolean reached(IntakeVoltageState servoVoltageState) {
        if (Arrays.asList(servoVoltageState.getState()).contains(currentState)) {
            reachedMap.replace(servoVoltageState, false);
            return false;
        }

        if (reachedMap.get(servoVoltageState)) {
            return true;
        }

        if (servoVoltageState.reached(getVoltage())) {
            reachedMap.replace(servoVoltageState, true);
            return true;
        }

        return false;
    }

    public static String intakeTwobarStateToString(IntakeArmState state) {
        return state.name();
    }

    public String intakeTwobarStateToString() {
        return intakeTwobarStateToString(currentState);
    }

    public void initReachedMap() {
        reachedMap.put(IntakeVoltageState.TRANSFER, true);
        reachedMap.put(IntakeVoltageState.PAST_MIDDLE_UP, true);
    }

    public double getVoltage() {
        return intakeArmVoltage.getVoltage();
    }

    @NonNull
    @Override
    public String toString() {
        return "IntakeArm";
    }

}
