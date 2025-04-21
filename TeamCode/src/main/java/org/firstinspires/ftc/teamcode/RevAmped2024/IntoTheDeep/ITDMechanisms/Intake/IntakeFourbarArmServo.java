package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.util.Arrays;
import java.util.HashMap;

import revAmped.components.Hardware.HwAnalogEncoder;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServoWithVoltage;

public class IntakeFourbarArmServo extends HwServoWithVoltage {
    public enum IntakeArmState implements ServoState{
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES,
        MIDDLE;

        @Override
        public float getPosition() {
            if (this == TRANSFER) {
                return ITDConstants.INTAKE_ARM_UP;
            } else if (this == INTAKE) {
                return ITDConstants.INTAKE_ARM_COLLECT;
            } else if (this == EDGE_SAMPLES) {
                return ITDConstants.INTAKE_ARM_EDGE_SAMPLES;
            } else if (this == MIDDLE) {
                return ITDConstants.INTAKE_ARM_MIDDLE;
            } else {
                return -1f;
            }
        }
    }

    public enum IntakeVoltageState implements ServoVoltageState {
        TRANSFER,
        PAST_MIDDLE_UP;

        public boolean reached(double voltage) {
            if (this == TRANSFER) {
                return voltage > ITDConstants.VOLTAGE_INTAKE_ARM_TRANSFER;
            } else {
                return voltage > ITDConstants.VOLTAGE_INTAKE_ARM_MIDDLE;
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

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id, boolean setPosition, IntakeArmState state, HwAnalogEncoder analogEncoder) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, state, analogEncoder);
    }

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id, float setPosition, IntakeArmState state, HwAnalogEncoder analogEncoder) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, state, analogEncoder);
    }

    public void setCurrentState(IntakeArmState state) {
        super.setCurrentState(state);
    }

    public void setCurrentState(IntakeArmState currentState, float position) {
        super.setCurrentState(currentState, position);
    }

    public IntakeArmState getCurrentState() {
        return (IntakeArmState) super.getCurrentState();
    }

    public boolean reached(IntakeVoltageState servoVoltageState) {
        return super.reached(servoVoltageState);
    }

    @Override
    public void initHashMap() {
        reachedMap.put(IntakeVoltageState.TRANSFER, true);
        reachedMap.put(IntakeVoltageState.PAST_MIDDLE_UP, true);
    }

    @NonNull
    @Override
    public String toString() {
        return "IntakeArm";
    }
}
