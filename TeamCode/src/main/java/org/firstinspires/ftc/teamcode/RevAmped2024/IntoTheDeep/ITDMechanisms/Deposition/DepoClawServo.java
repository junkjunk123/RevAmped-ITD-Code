package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.config.CenterStageConstants;

public class DepoClawServo extends HwServo {
    public enum ClawState {
        OPEN,
        CLOSED,
        LOOSE_CLOSED,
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
    public DepoClawServo(HardwareMap hardwareMap, String id, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
    }

    public DepoClawServo(HardwareMap hardwareMap, String id, float initialPosition, ClawState clawState) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
        currentState = clawState;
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

    public void specimenOpen() {
        setCurrentState(ClawState.OPEN, ITDConstants.SPEC_OPEN);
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
