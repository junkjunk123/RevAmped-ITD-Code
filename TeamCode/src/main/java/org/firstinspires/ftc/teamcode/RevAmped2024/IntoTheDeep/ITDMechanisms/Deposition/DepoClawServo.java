package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwSwitch;

public class DepoClawServo extends HwServo {
    public enum ClawState {
        OPEN,
        CLOSED,
        LOOSE_CLOSED,
        SUPER_LOOSE_CLOSED,
        SPECIMEN_INTAKE_OPEN
    }

    private ClawState currentState = ClawState.OPEN;
    private final HwSwitch clawSwitch;
    private boolean hasSample = false;

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @param initialPosition starting servo position
     * @throws IllegalArgumentException exception
     */
    public DepoClawServo(HardwareMap hardwareMap, String id, ClawState clawState, float initialPosition, HwSwitch clawSwitch) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
        currentState = clawState;
        this.clawSwitch = clawSwitch;
    }

    public DepoClawServo(HardwareMap hardwareMap, String id, ClawState clawState, HwSwitch clawSwitch) throws IllegalArgumentException {
        super(hardwareMap, id);
        this.clawSwitch = clawSwitch;
        setCurrentState(clawState);
        setInitialPosition(clawStateToPosition(clawState));
    }

    public DepoClawServo(HardwareMap hardwareMap, String id, HwSwitch clawSwitch) throws IllegalArgumentException {
        super(hardwareMap, id);
        this.clawSwitch = clawSwitch;
    }

    public float clawStateToPosition(ClawState currentState) {
        if (currentState == ClawState.OPEN) {
            return ITDConstants.DEPO_CLAW_OPEN;
        } else if (currentState == ClawState.CLOSED) {
            return ITDConstants.DEPO_CLAW_CLOSED;
        } else if (currentState == ClawState.LOOSE_CLOSED) {
            return ITDConstants.DEPO_CLAW_LOOSE_CLOSED;
        } else if (currentState == ClawState.SPECIMEN_INTAKE_OPEN) {
            return ITDConstants.SPEC_OPEN;
        } else if (currentState == ClawState.SUPER_LOOSE_CLOSED) {
            return ITDConstants.DEPO_CLAW_SUPER_LOOSE;
        } else {
            return -1f;
        }
    }

    public void open() {
        currentState = ClawState.OPEN;
        setPosition(ITDConstants.DEPO_CLAW_OPEN);
        hasSample = false;
    }

    public void close() {
        currentState = ClawState.CLOSED;
        setPosition(ITDConstants.DEPO_CLAW_CLOSED);
    }

    public void looseClose() {
        currentState = ClawState.LOOSE_CLOSED;
        setPosition(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
    }

    public void specimenIntake() {
        currentState = ClawState.SPECIMEN_INTAKE_OPEN;
        setPosition(ITDConstants.SPEC_OPEN);
        hasSample = false;
    }

    public void superLooseClose() {
        currentState = ClawState.SUPER_LOOSE_CLOSED;
        setPosition(ITDConstants.DEPO_CLAW_SUPER_LOOSE);
    }

    public void setCurrentState(ClawState currentState) {
        this.currentState = currentState;
        float set = clawStateToPosition(currentState);

        if (set != -1f) {
            setPosition(set);
        }

        if (isOpen()) {
            hasSample = false;
        }
    }

    public void setCurrentState(ClawState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);

        if (isOpen()) {
            hasSample = false;
        }
    }

    public ClawState getCurrentState() {
        return currentState;
    }

    public static String clawStateToString(ClawState state) {
        return state.name();
    }

    public String clawStateToString() {
        return clawStateToString(currentState);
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
