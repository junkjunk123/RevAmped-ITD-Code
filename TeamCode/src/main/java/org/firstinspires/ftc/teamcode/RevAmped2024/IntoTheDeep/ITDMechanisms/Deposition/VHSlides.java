package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class VHSlides extends HwServo {
    public enum MGNState {
        NEUTRAL,
        TRANSFER,
        RUNG_DEPO,
        SPECIMEN_INTAKE,
        BASKET_DEPO,
        GIVE_TO_HUMAN_PLAYER
    }

    private MGNState currentState = MGNState.NEUTRAL;

    public VHSlides(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }

    public MGNState getCurrentState() {
        return currentState;
    }

    public void setCurrentState(MGNState currentState) {
        this.currentState = currentState;
        float set = MGNStateToPosition(currentState);

        if (set != -1f) {
            setPosition(set);
        }
    }

    public float MGNStateToPosition(MGNState currentState) {
        if (currentState == MGNState.NEUTRAL) {
            return ITDConstants.VH_MGN_RIGHT_NEUTRAL;
        } else if (currentState == MGNState.TRANSFER) {
            return ITDConstants.VH_MGN_RIGHT_TRANSFER;
        } else if (currentState == MGNState.RUNG_DEPO) {
            return ITDConstants.VH_MGN_RIGHT_SPECIMEN_DEPO;
        } else if (currentState == MGNState.SPECIMEN_INTAKE || currentState == MGNState.GIVE_TO_HUMAN_PLAYER) {
            return ITDConstants.VH_MGN_RIGHT_SPECIMEN_INTAKE;
        } else if (currentState == MGNState.BASKET_DEPO) {
            return ITDConstants.VH_MGN_RIGHT_HIGH_BASKET;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(MGNState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    /**
     * @param change examples: -2/255f or 2/255f
     */
    public void MGNTransferFinetune(float change) {
        currentState = MGNState.TRANSFER;
        setPosition(ITDConstants.VH_MGN_RIGHT_TRANSFER + change);
    }

    public static String MGNStateToString(MGNState state) {
        return state.name();
    }

    public String MGNStateToString() {
        return MGNStateToString(currentState);
    }
}
