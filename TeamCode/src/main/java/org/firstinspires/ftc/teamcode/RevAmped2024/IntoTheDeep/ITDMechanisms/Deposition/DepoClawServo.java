package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class DepoClawServo extends HwServo {
    public enum ClawState {
        OPEN,
        CLOSED,
        LOOSE_CLOSED,
        SUPER_LOOSE_CLOSED,
        SPECIMEN_INTAKE_OPEN
    }

    private ClawState currentState = ClawState.OPEN;

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @param initialPosition starting servo position
     * @throws IllegalArgumentException exception
     */
    public DepoClawServo(HardwareMap hardwareMap, String id, ClawState clawState, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
        currentState = clawState;
    }

    public DepoClawServo(HardwareMap hardwareMap, String id, ClawState clawState) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(clawState);
        setInitialPosition(clawStateToPosition(clawState));
    }

    public DepoClawServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }

    public float clawStateToPosition(ClawState currentState) {
        if (currentState == ClawState.OPEN) {
            return ITDConstants.DEPO_CLAW_OPEN;
        } else if (currentState == ClawState.CLOSED) {
            return ITDConstants.DEPO_CLAW_CLOSED;
        } else if (currentState == ClawState.LOOSE_CLOSED) {
            return ITDConstants.DEPO_CLAW_LOOSE_CLOSED;
        } else if (currentState == ClawState.SPECIMEN_INTAKE_OPEN) {
            return ITDConstants.CLAW_SPECIMEN_INTAKE_OPEN;
        } else if (currentState == ClawState.SUPER_LOOSE_CLOSED) {
            return ITDConstants.DEPO_CLAW_SUPER_LOOSE;
        } else {
            return -1f;
        }
    }

    public void open() {
        currentState = ClawState.OPEN;
        setPosition(ITDConstants.DEPO_CLAW_OPEN);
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
        setPosition(ITDConstants.CLAW_SPECIMEN_INTAKE_OPEN);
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
    }

    public void setCurrentState(ClawState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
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
}
