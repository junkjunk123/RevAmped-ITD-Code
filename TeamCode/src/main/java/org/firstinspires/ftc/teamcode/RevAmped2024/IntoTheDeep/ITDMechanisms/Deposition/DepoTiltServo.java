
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

        @Override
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

    public DepoTiltServo(HardwareMap hardwareMap, String id, boolean setPosition, TiltState initialState) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState);
    }

    public DepoTiltServo(HardwareMap hardwareMap, String id, float setPosition, TiltState initialState) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState);
    }

    public void setCurrentState(TiltState currentState, float position) {
        super.setCurrentState(currentState, position);
    }

    public void setCurrentState(TiltState state) {
        super.setCurrentState(state);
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

    public TiltState getCurrentState() {
        return (TiltState) currentState;
    }

    @Override
    public TiltState getInitialState() {
        return (TiltState) super.getInitialState();
    }

    @NonNull
    @Override
    public String toString() {
        return "depoTilt";
    }
}
