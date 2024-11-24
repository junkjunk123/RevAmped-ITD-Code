package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class VHSlides {
    public final HwServo VH_MGN_RIGHT;
    public final HwServo VH_MGN_LEFT;

    public enum MGNState {
        NEUTRAL,
        TRANSFER,
        RUNG_DEPO,
        SPECIMEN_INTAKE,
        BASKET_DEPO
    }

    private MGNState currentMGNState = MGNState.NEUTRAL;

    public VHSlides(HwServo vhMgn, HwServo vhSLides) {
        VH_MGN_RIGHT = vhMgn;
        VH_MGN_LEFT = vhSLides;
    }

    public MGNState getCurrentMGNState() {
        return currentMGNState;
    }

    public void setCurrentMGNState(MGNState currentMGNState) {
        this.currentMGNState = currentMGNState;

        if (currentMGNState == MGNState.NEUTRAL) {
            VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_NEUTRAL);
            VH_MGN_LEFT.setPosition(ITDConstants.VH_MGN_LEFT_NEUTRAL);
        } else if (currentMGNState == MGNState.TRANSFER) {
            VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_TRANSFER);
            VH_MGN_LEFT.setPosition(ITDConstants.VH_MGN_LEFT_TRANSFER);
        } else if (currentMGNState == MGNState.RUNG_DEPO) {
            VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_SPECIMEN_DEPO);
            VH_MGN_LEFT.setPosition(ITDConstants.VH_MGN_LEFT_SPECIMEN_DEPO);
        } else if (currentMGNState == MGNState.SPECIMEN_INTAKE) {
            VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_SPECIMEN_INTAKE);
            VH_MGN_LEFT.setPosition(ITDConstants.VH_MGN_LEFT_SPECIMEN_INTAKE);
        } else if (currentMGNState == MGNState.BASKET_DEPO) {
            VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_HIGH_BASKET);
            VH_MGN_LEFT.setPosition(ITDConstants.VH_MGN_LEFT_HIGH_BASKET);
        }
    }

    /**
     * @param change examples: -2/255f or 2/255f
     */
    public void MGNTransferFinetune(float change) {
        currentMGNState = MGNState.TRANSFER;
        VH_MGN_RIGHT.setPosition(ITDConstants.VH_MGN_RIGHT_TRANSFER + change);
    }
}
