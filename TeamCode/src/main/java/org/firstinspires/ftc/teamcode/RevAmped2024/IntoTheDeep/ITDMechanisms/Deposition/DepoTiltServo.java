package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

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

    private TiltState currentState = TiltState.TRANSFER;

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @throws IllegalArgumentException exception
     */
    public DepoTiltServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }

    public DepoTiltServo(HardwareMap hardwareMap, String id, TiltState tiltState) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(tiltState);
        setInitialPosition(tiltStateToPosition(tiltState));
    }

    public DepoTiltServo(HardwareMap hardwareMap, String id, TiltState tiltState, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
        currentState = tiltState;
    }

    public float tiltStateToPosition(TiltState currentState) {
        if (currentState == TiltState.LOW_BASKET || currentState == TiltState.HIGH_BASKET) {
            return ITDConstants.DEPO_TILT_HIGH_BASKET;
        } else if (currentState == TiltState.SPECIMEN_INTAKE || currentState == TiltState.GIVE_TO_HUMAN_PLAYER) {
            return ITDConstants.DEPO_TILT_SPECIMEN_INTAKE;
        } else if (currentState == TiltState.TRANSFER) {
            return ITDConstants.DEPO_TILT_TRANSFER;
        } else if (currentState == TiltState.NEUTRAL) {
            return ITDConstants.DEPO_TILT_NEUTRAL;
        } else if (currentState == TiltState.HIGH_RUNG){
            return ITDConstants.DEPO_TILT_HIGH_RUNG;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(TiltState currentState) {
        this.currentState = currentState;
        float set = tiltStateToPosition(currentState);

        if (set != -1f) {
            setPosition(set);
        }
    }

    public void setCurrentState(TiltState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public void specDepoDownInitial() {
        setCurrentState(TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_INITIAL);
    }

    public void specDepoDownFinal() {
        setCurrentState(TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_FINAL);
    }

    public void sampleDepoAutoDownFinal() {
        setCurrentState(TiltState.HIGH_BASKET, ITDConstants.DEPO_TILT_BASKET_AUTO_FINAL);
    }
    public void sampleDepoAutoDownInitial() {
        setCurrentState(TiltState.HIGH_BASKET, ITDConstants.DEPO_TILT_BASKET_AUTO_INITIAL);
    }

    public void prepForSpecDepo() {
        setCurrentState(TiltState.SPECIMEN_INTAKE, ITDConstants.DEPO_TILT_PREP_FOR_SPEC_DEPO);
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

    @NonNull
    @Override
    public String toString() {
        return "depoTilt";
    }
}
