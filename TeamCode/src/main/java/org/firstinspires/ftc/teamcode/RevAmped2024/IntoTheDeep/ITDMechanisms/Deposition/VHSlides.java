package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwVoltageSensor;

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
    private final HwVoltageSensor MGNVoltage;
    private boolean reached = true;
    private boolean reached1 = true;

    public VHSlides(HardwareMap hardwareMap, String id, HwVoltageSensor mgnVoltage) throws IllegalArgumentException {
        super(hardwareMap, id);
        MGNVoltage = mgnVoltage;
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
            return ITDConstants.VH_MGN_NEUTRAL;
        } else if (currentState == MGNState.TRANSFER) {
            return ITDConstants.VH_MGN_TRANSFER;
        } else if (currentState == MGNState.RUNG_DEPO) {
            return ITDConstants.VH_MGN_SPECIMEN_DEPO;
        } else if (currentState == MGNState.SPECIMEN_INTAKE || currentState == MGNState.GIVE_TO_HUMAN_PLAYER) {
            return ITDConstants.VH_MGN_SPECIMEN_INTAKE;
        } else if (currentState == MGNState.BASKET_DEPO) {
            return ITDConstants.VH_MGN_HIGH_BASKET;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(MGNState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    @Override
    public void setPosition(float position) {
        if (getPosition() != position) {
            reached = false;
            reached1 = false;
        }

        super.setPosition(position);
    }

    /**
     * @param change examples: -2/255f or 2/255f
     */
    public void MGNTransferFinetune(float change) {
        currentState = MGNState.TRANSFER;
        setPosition(ITDConstants.VH_MGN_TRANSFER + change);
    }

    public static String MGNStateToString(MGNState state) {
        return state.name();
    }

    public String MGNStateToString() {
        return MGNStateToString(currentState);
    }

    public boolean atSpecDepoForTurret() {
        if (currentState != MGNState.RUNG_DEPO) {
            return false;
        } else if (reached) {
            return true;
        } else {
            reached = MGNVoltage.getVoltage() < ITDConstants.VOLTAGE_MGNS_AT_SPEC_DEPO;
        }

        return reached;
    }

    public boolean atSpecIntakeForTurret() {
        if (currentState != MGNState.SPECIMEN_INTAKE) {
            return false;
        } else if (reached) {
            return true;
        } else {
            reached = MGNVoltage.getVoltage() > ITDConstants.VOLTAGE_MGNS_AT_SPEC_INTAKE_FOR_TURRET;
        }

        return reached;
    }

    public boolean atSpecIntakeForVslides() {
        if (currentState != MGNState.SPECIMEN_INTAKE) {
            return false;
        } else if (reached1) {
            return true;
        } else {
            reached1 = MGNVoltage.getVoltage() > ITDConstants.VOLTAGE_MGNS_AT_SPEC_INTAKE_FOR_VSLIDES;
        }

        return reached1;
    }

    public void specDepoDownFinal() {
        setCurrentState(MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_AUTO_RUNG_DEPO);
    }

    public boolean atNeutral() {
        if (currentState != MGNState.NEUTRAL) {
            return false;
        } else if (reached) {
            return true;
        } else {
            reached = MGNVoltage.getVoltage() < ITDConstants.VOLTAGE_MGNS_AT_NEUTRAL;
        }

        return reached;
    }

    public boolean atBasketDepo() {
        if (currentState != MGNState.BASKET_DEPO) {
            return false;
        } else if (reached) {
            return true;
        } else {
            reached = MGNVoltage.getVoltage() < ITDConstants.VOLTAGE_MGNS_BASKET_DEPO;
        }

        return reached;
    }

    @Override
    public void update() {
        MGNVoltage.update();
        super.update();
    }
}
