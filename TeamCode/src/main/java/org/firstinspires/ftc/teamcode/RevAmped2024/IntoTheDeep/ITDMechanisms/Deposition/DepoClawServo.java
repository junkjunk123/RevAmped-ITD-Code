
package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;
import revAmped.components.Hardware.HwSwitch;

public class DepoClawServo extends HwServo2 {
    public enum ClawState implements ServoState {
        OPEN,
        CLOSED,
        LOOSE_CLOSED,
        SUPER_LOOSE_CLOSED,
        SPECIMEN_INTAKE_OPEN;

        @Override
        public float getPosition() {
            if (this == OPEN) {
                return ITDConstants.DEPO_CLAW_OPEN;
            } else if (this == CLOSED) {
                return ITDConstants.DEPO_CLAW_CLOSED;
            } else if (this == LOOSE_CLOSED) {
                return ITDConstants.DEPO_CLAW_LOOSE_CLOSED;
            } else if (this == SUPER_LOOSE_CLOSED) {
                return ITDConstants.DEPO_CLAW_SUPER_LOOSE;
            }else if (this == SPECIMEN_INTAKE_OPEN) {
                return ITDConstants.SPEC_OPEN;
            } else {
                return -1f;
            }
        }
    }

    private final HwSwitch clawSwitch;
    private boolean hasSample = false;

    public DepoClawServo(HardwareMap hardwareMap, String id, boolean setPosition, HwSwitch clawSwitch, ClawState initialState) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState);
        this.clawSwitch = clawSwitch;
    }

    public void open() {
        setCurrentState(ClawState.OPEN);
        hasSample = false;
    }

    public void close() {
        setCurrentState(ClawState.CLOSED);
    }

    public void looseClose() {
        setCurrentState(ClawState.LOOSE_CLOSED);
    }

    public void specimenIntake() {
        setCurrentState(ClawState.SPECIMEN_INTAKE_OPEN);
        hasSample = false;
    }

    public void superLooseClose() {
        setCurrentState(ClawState.SUPER_LOOSE_CLOSED);
    }

    public void setCurrentState(ClawState currentState) {
        super.setCurrentState(currentState);

        if (isOpen()) {
            hasSample = false;
        }
    }

    public void setCurrentState(ClawState currentState, float position) {
        super.setCurrentState(currentState, position);

        if (isOpen()) {
            hasSample = false;
        }
    }

    public ClawState getCurrentState() {
        return (ClawState) currentState;
    }

    @Override
    public ClawState getInitialState() {
        return (ClawState) super.getInitialState();
    }

    public boolean isOpen() {
        return currentState != ClawState.LOOSE_CLOSED && currentState != ClawState.CLOSED && currentState != ClawState.SUPER_LOOSE_CLOSED;
    }

    public boolean hasSample() {
        if (isOpen()) {
            return false;
        } else if (hasSample) {
            return true;
        }

        hasSample = clawSwitch.isTouch();
        return hasSample;
    }

    @Override
    public void update() {
        clawSwitch.update();
        super.update();
    }

    @NonNull
    @Override
    public String toString() {
        return "depoClaw";
    }
}
