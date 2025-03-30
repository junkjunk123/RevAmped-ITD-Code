package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;

public class DepoTiltServo extends HwServo2 {
    public enum TiltState implements ServoState {
        SPECIMEN_INTAKE,
        GIVE_TO_HUMAN_PLAYER,
        HIGH_BASKET,
        LOW_BASKET,
        NEUTRAL,
        TRANSFER,
        HIGH_RUNG;

        public String getName() {
            return this.name();
        }

        public float getPosition() {
            if (this == SPECIMEN_INTAKE) {
                return ITDConstants.DEPO_TILT_SPECIMEN_INTAKE;
            } else if (this == GIVE_TO_HUMAN_PLAYER) {
                return ITDConstants.DEPO_TILT_SPECIMEN_INTAKE;
            } else if (this == HIGH_BASKET) {
                return ITDConstants.DEPO_TILT_HIGH_BASKET;
            } else if (this == LOW_BASKET) {
                return ITDConstants.DEPO_TILT_HIGH_BASKET;
            } else if (this == NEUTRAL) {
                return ITDConstants.DEPO_TILT_NEUTRAL;
            } else if (this == TRANSFER) {
                return ITDConstants.DEPO_TILT_TRANSFER;
            } else if (this == HIGH_RUNG) {
                return ITDConstants.DEPO_TILT_HIGH_RUNG;
            } else {
                return -1f;
            }
        }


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
        super(hardwareMap, id, true);
    }

    public DepoTiltServo(HardwareMap hardwareMap, String id, TiltState tiltState, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, true);
        currentState = tiltState;
    }


    public void setCurrentState(TiltState currentState, float position) {
        super.setCurrentState(currentState, position);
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

    @Override
    protected ServoState getInitialState() {
        return null;
    }

    @NonNull
    @Override
    public String toString() {
        return "depoTilt";
    }
}
