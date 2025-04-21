package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwAnalogEncoder;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServoWithVoltage;

public class VHSlides extends HwServoWithVoltage {
    public enum MGNState implements ServoState {
        NEUTRAL,
        TRANSFER,
        RUNG_DEPO,
        SPECIMEN_INTAKE,
        BASKET_DEPO,
        GIVE_TO_HUMAN_PLAYER;

        @Override
        public float getPosition() {
            if (this == MGNState.NEUTRAL) {
                return ITDConstants.VH_MGN_NEUTRAL;
            } else if (this == MGNState.TRANSFER) {
                return ITDConstants.VH_MGN_TRANSFER;
            } else if (this == MGNState.RUNG_DEPO) {
                return ITDConstants.VH_MGN_SPECIMEN_DEPO;
            } else if (this == MGNState.SPECIMEN_INTAKE || this == MGNState.GIVE_TO_HUMAN_PLAYER) {
                return ITDConstants.VH_MGN_SPECIMEN_INTAKE;
            } else if (this == MGNState.BASKET_DEPO) {
                return ITDConstants.VH_MGN_HIGH_BASKET;
            } else {
                return -1f;
            }
        }
    }

    public enum MGNVoltageState implements ServoVoltageState {
        AT_SPEC_DEPO_FOR_TURRET,
        AT_SPEC_INTAKE_FOR_TURRET,
        AT_SPEC_INTAKE_FOR_VSLIDES,
        AT_BASKET_DEPO;

        @Override
        public boolean reached(double voltage) {
            if (this == AT_SPEC_DEPO_FOR_TURRET) {
                return voltage < ITDConstants.VOLTAGE_MGNS_AT_SPEC_DEPO;
            } else if (this == AT_SPEC_INTAKE_FOR_TURRET) {
                return voltage > ITDConstants.VOLTAGE_MGNS_AT_SPEC_INTAKE_FOR_TURRET;
            } else if (this == AT_SPEC_INTAKE_FOR_VSLIDES) {
                return voltage > ITDConstants.VOLTAGE_MGNS_AT_SPEC_INTAKE_FOR_VSLIDES;
            } else if (this == AT_BASKET_DEPO) {
                return voltage < ITDConstants.VOLTAGE_MGNS_BASKET_DEPO;
            }

            return true;
        }

        @Override
        public MGNState[] getState() {
            if (this == AT_SPEC_DEPO_FOR_TURRET) {
                return new MGNState[] {MGNState.RUNG_DEPO};
            } else if (this == AT_SPEC_INTAKE_FOR_TURRET) {
                return new MGNState[] {MGNState.SPECIMEN_INTAKE};
            } else if (this == AT_SPEC_INTAKE_FOR_VSLIDES) {
                return new MGNState[] {MGNState.SPECIMEN_INTAKE};
            } else if (this == AT_BASKET_DEPO) {
                return new MGNState[] {MGNState.BASKET_DEPO};
            }

            return null;
        }
    }

    public VHSlides(HardwareMap hardwareMap, String id, boolean setPosition, MGNState initialState, HwAnalogEncoder mgnVoltage) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState, mgnVoltage);
    }

    public VHSlides(HardwareMap hardwareMap, String id, float setPosition, MGNState initialState, HwAnalogEncoder mgnVoltage) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState, mgnVoltage);
    }

    public MGNState getCurrentState() {
        return (MGNState) super.getCurrentState();
    }

    public void setCurrentState(MGNState currentState) {
        super.setCurrentState(currentState);
    }

    public void setCurrentState(MGNState currentState, float position) {
        super.setCurrentState(currentState, position);
    }

    /**
     * @param change examples: -2/255f or 2/255f
     */
    public void MGNTransferFinetune(float change) {
        setCurrentState(MGNState.TRANSFER, ITDConstants.VH_MGN_TRANSFER + change);
    }

    public void specDepoDownFinal() {
        setCurrentState(MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_FINAL_RUNG_DEPO);
    }

    public boolean reached(MGNVoltageState state) {
        return super.reached(state);
    }

    @Override
    protected void initHashMap() {
        reachedMap.put(MGNVoltageState.AT_SPEC_DEPO_FOR_TURRET, false);
        reachedMap.put(MGNVoltageState.AT_SPEC_INTAKE_FOR_TURRET, false);
        reachedMap.put(MGNVoltageState.AT_SPEC_INTAKE_FOR_VSLIDES, false);
        reachedMap.put(MGNVoltageState.AT_BASKET_DEPO, false);
    }

    public boolean atSpecDepoForTurret() {
        return reached(MGNVoltageState.AT_SPEC_DEPO_FOR_TURRET);
    }

    public boolean atSpecIntakeForTurret() {
        return reached(MGNVoltageState.AT_SPEC_INTAKE_FOR_TURRET);
    }

    public boolean atSpecIntakeForVslides() {
        return reached(MGNVoltageState.AT_SPEC_INTAKE_FOR_VSLIDES);
    }

    @NonNull
    @Override
    public String toString() {
        return "VHSlides";
    }
}
