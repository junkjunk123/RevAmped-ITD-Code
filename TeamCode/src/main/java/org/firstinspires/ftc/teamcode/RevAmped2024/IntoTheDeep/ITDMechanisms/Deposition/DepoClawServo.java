package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.util.Arrays;
import java.util.HashMap;

import revAmped.components.Hardware.HwAnalogEncoder;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServoWithVoltage;
import revAmped.components.Hardware.HwSwitch;

public class DepoClawServo extends HwServoWithVoltage {
    public enum ClawState implements ServoState {
        OPEN,
        CLOSED,
        LOOSE_CLOSED,
        SUPER_LOOSE_CLOSED,
        SPECIMEN_INTAKE_OPEN;

        @Override
        public float getPosition() {
            if (this == ClawState.OPEN) {
                return ITDConstants.DEPO_CLAW_OPEN;
            } else if (this == ClawState.CLOSED) {
                return ITDConstants.DEPO_CLAW_CLOSED;
            } else if (this == ClawState.LOOSE_CLOSED) {
                return ITDConstants.DEPO_CLAW_LOOSE_CLOSED;
            } else if (this == ClawState.SPECIMEN_INTAKE_OPEN) {
                return ITDConstants.SPEC_OPEN;
            } else if (this == ClawState.SUPER_LOOSE_CLOSED) {
                return ITDConstants.DEPO_CLAW_SUPER_LOOSE;
            } else {
                return -1f;
            }
        }
    }

    public enum ClawVoltageState implements ServoVoltageState{
        FULL_CLOSED,
        GRABBED_TRANSFER,
        OPENED;

        public boolean reached(double voltage) {
            if (this == GRABBED_TRANSFER) {
                return voltage > ITDConstants.VOLTAGE_CLAW_TRANSFER_CLOSED;
            } else if (this == FULL_CLOSED) {
                return voltage > ITDConstants.VOLTAGE_CLAW_FULL_CLOSED;
            } else if (this == OPENED) {
                return voltage > ITDConstants.VOLTAGE_CLAW_OPENED;
            } else {
                return true;
            }
        }

        public ClawState[] getState() {
            if (this == GRABBED_TRANSFER) {
                return new ClawState[] {ClawState.LOOSE_CLOSED, ClawState.CLOSED, ClawState.SUPER_LOOSE_CLOSED};
            } else if (this == FULL_CLOSED) {
                return new ClawState[] {ClawState.CLOSED};
            } else if (this == OPENED) {
                return new ClawState[] {ClawState.OPEN, ClawState.SPECIMEN_INTAKE_OPEN};
            } else {
                return null;
            }
        }
    }

    public DepoClawServo(HardwareMap hardwareMap, String id, boolean setPosition, ClawState clawState, HwAnalogEncoder clawVoltage) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, clawState, clawVoltage);
    }

    public DepoClawServo(HardwareMap hardwareMap, String id, float setPosition, ClawState clawState, HwAnalogEncoder clawVoltage) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, clawState, clawVoltage);
    }

    public void open() {
        setCurrentState(ClawState.OPEN);
    }

    public void close() {
        setCurrentState(ClawState.CLOSED);
    }

    public void looseClose() {
        setCurrentState(ClawState.LOOSE_CLOSED);
    }

    public void specimenIntake() {
        setCurrentState(ClawState.SPECIMEN_INTAKE_OPEN);
    }

    public void superLooseClose() {
        setCurrentState(ClawState.SUPER_LOOSE_CLOSED);
    }

    public void setCurrentState(ClawState currentState) {
        super.setCurrentState(currentState);
    }

    public void setCurrentState(ClawState currentState, float position) {
        super.setCurrentState(currentState, position);
    }

    public ClawState getCurrentState() {
        return (ClawState) super.getCurrentState();
    }

    public boolean isOpen() {
        return currentState != ClawState.LOOSE_CLOSED && currentState != ClawState.CLOSED && currentState != ClawState.SUPER_LOOSE_CLOSED;
    }

    public boolean hasSample() {
        return reachedMap.get(ClawVoltageState.FULL_CLOSED) || reached(ClawVoltageState.GRABBED_TRANSFER);
    }

    @Override
    public void initHashMap() {
        reachedMap.put(ClawVoltageState.FULL_CLOSED, false);
        reachedMap.put(ClawVoltageState.OPENED, false);
        reachedMap.put(ClawVoltageState.GRABBED_TRANSFER, false);
    }

    public boolean reached(ClawVoltageState servoVoltageState) {
        return super.reached(servoVoltageState);
    }

    @NonNull
    @Override
    public String toString() {
        return "depoClaw";
    }
}
