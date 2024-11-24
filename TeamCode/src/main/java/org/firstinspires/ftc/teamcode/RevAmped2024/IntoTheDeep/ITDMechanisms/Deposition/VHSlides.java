package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class VHSlides {
    public final HwServo VH_MGN; //RIGHT
    public final HwServo VH_SLides; //LEFT

    public enum MGNState {
        NEUTRAL,
        TRANSFER,
        RUNG_DEPO,
        SPECIMEN_INTAKE,
        BASKET_DEPO
    }

    private MGNState currentMGNState;

    public enum SlideState {
        NEUTRAL,
        TRANSFER,
        RUNG_DEPO
    }

    private SlideState currentSlideState;

    public VHSlides(HwServo vhMgn, HwServo vhSLides) {
        VH_MGN = vhMgn;
        VH_SLides = vhSLides;
    }

    public SlideState getCurrentSlideState() {
        return currentSlideState;
    }

    public MGNState getCurrentMGNState() {
        return currentMGNState;
    }

    public void setCurrentMGNState(MGNState currentMGNState) {
        this.currentMGNState = currentMGNState;

        if (currentMGNState == MGNState.NEUTRAL) {
            VH_MGN.setPosition(ITDConstants.VH_MGN_NEUTRAL);
        } else if (currentMGNState == MGNState.TRANSFER) {
            VH_MGN.setPosition(ITDConstants.VH_MGN_TRANSFER);
        } else if (currentMGNState == MGNState.RUNG_DEPO) {
            VH_MGN.setPosition(ITDConstants.VH_MGN_SPECIMEN_DEPO);
        } else if (currentMGNState == MGNState.SPECIMEN_INTAKE) {
            VH_MGN.setPosition(ITDConstants.VH_MGN_SPECIMEN_INTAKE);
        } else if (currentMGNState == MGNState.BASKET_DEPO) {
            VH_MGN.setPosition(ITDConstants.VH_MGN_HIGH_BASKET);
        }
    }

    public void setCurrentSlideState(SlideState currentSlideState) {
        this.currentSlideState = currentSlideState;

        if (currentSlideState == SlideState.TRANSFER) {
            VH_SLides.setPosition(ITDConstants.VH_SLIDE_TRANSFER);
        } else if (currentSlideState == SlideState.NEUTRAL) {
            VH_SLides.setPosition(ITDConstants.VH_SLIDE_NEUTRAL);
        } else if (currentSlideState == SlideState.RUNG_DEPO) {
            VH_SLides.setPosition(ITDConstants.VHSLIDE_SLIDE_SPECIMEN_DEPO);
        }
    }

    /**
     * @param change examples: -2/255f or 2/255f
     */
    public void MGNTransferFinetune(float change) {
        currentMGNState = MGNState.TRANSFER;
        VH_MGN.setPosition(ITDConstants.VH_MGN_TRANSFER + change);
    }
}
