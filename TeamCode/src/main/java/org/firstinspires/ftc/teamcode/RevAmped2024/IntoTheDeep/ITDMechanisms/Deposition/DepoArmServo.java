
package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwAnalogEncoder;
import revAmped.components.Hardware.HwServo2;
import revAmped.components.Hardware.HwServoWithVoltage;

public class DepoArmServo extends HwServoWithVoltage {
    public DepoArmServo(HardwareMap hardwareMap, String id, boolean setPosition, ArmState initialState, HwAnalogEncoder voltage) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState, voltage);
    }

    public DepoArmServo(HardwareMap hardwareMap, String id, float setPosition, ArmState initialState, HwAnalogEncoder voltage) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState, voltage);
    }

    public enum ArmState implements HwServo2.ServoState {
        LOW_BASKET,
        HIGH_BASKET,
        HIGH_RUNG,
        NEUTRAL,
        TRANSFER,
        SPECIMEN_INTAKE,
        GIVE_TO_HUMAN_PLAYER,
        HIGH_BASKET_AUTO;

        @Override
        public float getPosition() {
            if (this == ArmState.LOW_BASKET || this == ArmState.HIGH_BASKET) {
                return ITDConstants.DEPO_ARM_HIGH_BASKET;
            } else if (this == ArmState.SPECIMEN_INTAKE || this == ArmState.GIVE_TO_HUMAN_PLAYER) {
                return ITDConstants.DEPO_ARM_SPECIMEN_INTAKE;
            } else if (this == ArmState.TRANSFER) {
                return ITDConstants.DEPO_ARM_TRANSFER;
            } else if (this == ArmState.NEUTRAL) {
                return ITDConstants.DEPO_ARM_NEUTRAL;
            } else if (this == ArmState.HIGH_RUNG){
                return ITDConstants.DEPO_ARM_HIGH_RUNG;
            } else if (this == ArmState.HIGH_BASKET_AUTO) {
                return ITDConstants.DEPO_ARM_BASKET_AUTO;
            } else {
                return -1f;
            }
        }
    }

    public enum ArmVoltageState implements HwServoWithVoltage.ServoVoltageState {
        AT_BASKET_DEPO_FOR_WRIST,
        AT_SPEC_INTAKE_FOR_TURRET,
        AT_BASKET_DEPO_FOR_TURRET,
        BELOW_BASKET_DEPO_FOR_CLAW;

        @Override
        public boolean reached(double voltage) {
            if (this == AT_BASKET_DEPO_FOR_WRIST) {
                return voltage <= ITDConstants.VOLTAGE_DEPO_ARM_BASKET_DEPO_FOR_WRIST && voltage > ITDConstants.VOLTAGE_DEPO_ARM_BASKET_DEPO_FOR_WRIST_MIN;
            } else if (this == AT_SPEC_INTAKE_FOR_TURRET) {
                return voltage < ITDConstants.VOLTAGE_DEPO_ARM_SPEC_INTAKE;
            } else if (this == AT_BASKET_DEPO_FOR_TURRET) {
                return voltage <= ITDConstants.VOLTAGE_DEPO_ARM_AUTO_TURRET;
            } else if (this == BELOW_BASKET_DEPO_FOR_CLAW) {
                return voltage >= ITDConstants.VOLTAGE_DEPO_ARM_AUTO_TURRET;
            }

            return true;
        }

        @Override
        public ArmState[] getState() {
            if (this == AT_BASKET_DEPO_FOR_WRIST) {
                return new ArmState[] {ArmState.HIGH_BASKET, ArmState.LOW_BASKET};
            } else if (this == AT_SPEC_INTAKE_FOR_TURRET) {
                return new ArmState[] {ArmState.SPECIMEN_INTAKE};
            } else if (this == AT_BASKET_DEPO_FOR_TURRET) {
                return new ArmState[] {ArmState.HIGH_BASKET_AUTO};
            }

            return null;
        }
    }

    public void setCurrentState(ArmState currentState) {
        super.setCurrentState(currentState);
    }

    public void setCurrentState(ArmState currentState, float position) {
        super.setCurrentState(currentState, position);
    }

    public ArmState getCurrentState() {
        return (ArmState) currentState;
    }

    @Override
    public ArmState getInitialState() {
        return (ArmState) super.getInitialState();
    }

    public void specDepoDownInitial() {
        setCurrentState(ArmState.HIGH_RUNG, ITDConstants.DOWN_RUNG_ARM_INITIAL);
    }

    public void specDepoDownFinal() {
        setCurrentState(ArmState.HIGH_RUNG, ITDConstants.DOWN_RUNG_ARM_FINAL);
    }

    public void specDepoStraightClipFinal() {
        setCurrentState(ArmState.HIGH_RUNG, ITDConstants.DEPO_ARM_RUNG_FINAL);
    }

    public boolean pastMGNsForWrist() {
        return getVoltage() <= ITDConstants.VOLTAGE_DEPO_ARM_BASKET_DEPO_FOR_WRIST;
    }

    public boolean isExteriorState(ArmState state) {
        return state == ArmState.LOW_BASKET || state == ArmState.HIGH_BASKET || state == ArmState.HIGH_RUNG || state == ArmState.SPECIMEN_INTAKE
                || state == ArmState.GIVE_TO_HUMAN_PLAYER;
    }

    public boolean isExteriorState() {
        return isExteriorState((ArmState) currentState);
    }

    public boolean belowMGNS() {
        return getVoltage() >= ITDConstants.VOLTAGE_DEPO_ARM_BELOW_MGNS;
    }

    @Override
    protected void initHashMap() {
        reachedMap.put(ArmVoltageState.AT_BASKET_DEPO_FOR_WRIST, false);
        reachedMap.put(ArmVoltageState.AT_SPEC_INTAKE_FOR_TURRET, false);
        reachedMap.put(ArmVoltageState.AT_BASKET_DEPO_FOR_TURRET, false);
        reachedMap.put(ArmVoltageState.BELOW_BASKET_DEPO_FOR_CLAW, false);
    }

    public boolean reached(ArmVoltageState state) {
        return super.reached(state);
    }

    public boolean atBasketDepoForWrist() {
        return reached(ArmVoltageState.AT_BASKET_DEPO_FOR_WRIST);
    }

    public boolean atBasketDepoForTurret() {
        return reached(ArmVoltageState.AT_BASKET_DEPO_FOR_TURRET);
    }

    public boolean atSpecIntakeForTurret() {
        return reached(ArmVoltageState.AT_SPEC_INTAKE_FOR_TURRET);
    }

    public boolean belowBasketDepoForClaw() {
        return reached(ArmVoltageState.BELOW_BASKET_DEPO_FOR_CLAW);
    }

    @NonNull
    @Override
    public String toString() {
        return "depoArm";
    }
}
