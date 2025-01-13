package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class DepoTiltServo extends HwServo {
    public enum TiltState {
        SPECIMEN_INTAKE,
        GIVE_TO_HUMAN_PLAYER,
        HIGH_BASKET,
        LOW_BASKET,
        NEUTRAL,
        TRANSFER,
        HIGH_RUNG
    }

    private TiltState currentState = TiltState.NEUTRAL;

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @param initialPosition starting servo position
     * @throws IllegalArgumentException exception
     */
    public DepoTiltServo(HardwareMap hardwareMap, String id, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
    }

    public DepoTiltServo(HardwareMap hardwareMap, String id, float initialPosition, TiltState tiltState) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
        currentState = tiltState;
    }

    public void setCurrentState(TiltState currentState) {
        this.currentState = currentState;

        if (currentState == TiltState.LOW_BASKET || currentState == TiltState.HIGH_BASKET) {
            setPosition(ITDConstants.DEPO_TILT_HIGH_BASKET);
        } else if (currentState == TiltState.SPECIMEN_INTAKE || currentState == TiltState.GIVE_TO_HUMAN_PLAYER) {
            setPosition(ITDConstants.DEPO_TILT_SPECIMEN_INTAKE);
        } else if (currentState == TiltState.TRANSFER) {
            setPosition(ITDConstants.DEPO_TILT_TRANSFER);
        } else if (currentState == TiltState.NEUTRAL) {
            setPosition(ITDConstants.DEPO_TILT_NEUTRAL);
        } else if (currentState == TiltState.HIGH_RUNG) {
            setPosition(ITDConstants.DEPO_TILT_HIGH_RUNG);
        }
    }

    public void setCurrentState(TiltState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public static String tiltStateToString(TiltState state) {
        return state.name();
    }

    public String tiltStateToString() {
        return tiltStateToString(currentState);
    }

    public TiltState getCurrentState() {
        return currentState;
    }
}
