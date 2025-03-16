package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class VHSlides {
    public final HwServo VH_MGN_RIGHT;

    public enum MGNState {
        NEUTRAL,
        TRANSFER,
        RUNG_DEPO,
        SPECIMEN_INTAKE,
        BASKET_DEPO,
        GIVE_TO_HUMAN_PLAYER
    }

    private MGNState currentState = MGNState.NEUTRAL;

    public VHSlides(HwServo VH_MGN_RIGHT) {
        this.VH_MGN_RIGHT = VH_MGN_RIGHT;
    }

    public VHSlides(HwServo VH_MGN_RIGHT, MGNState mgnState) {
        this.VH_MGN_RIGHT = VH_MGN_RIGHT;
        currentState = mgnState;
    }

    public MGNState getCurrentState() {
        return currentState;
    }

    public void setCurrentState(MGNState currentState) {
        this.currentState = currentState;

        if (currentState == MGNState.NEUTRAL) {
            VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_NEUTRAL);
        } else if (currentState == MGNState.TRANSFER) {
            VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_TRANSFER);
        } else if (currentState == MGNState.RUNG_DEPO) {
            VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_SPECIMEN_DEPO);
        } else if (currentState == MGNState.SPECIMEN_INTAKE || currentState == MGNState.GIVE_TO_HUMAN_PLAYER) {
            VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_SPECIMEN_INTAKE);
        } else if (currentState == MGNState.BASKET_DEPO) {
            VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_HIGH_BASKET);
        }
    }

    public void setCurrentState(MGNState currentState, float position) {
        this.currentState = currentState;
        VH_MGN_RIGHT.setPosition(position);
    }

    /**
     * @param change examples: -2/255f or 2/255f
     */
    public void MGNTransferFinetune(float change) {
        currentState = MGNState.TRANSFER;
        VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_TRANSFER + change);
    }

    public static String MGNStateToString(MGNState state) {
        return state.name();
    }

    public String MGNStateToString() {
        return MGNStateToString(currentState);
    }
}
