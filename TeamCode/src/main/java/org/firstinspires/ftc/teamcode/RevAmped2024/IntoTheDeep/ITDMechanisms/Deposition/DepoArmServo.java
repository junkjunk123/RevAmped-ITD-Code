package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwVoltageSensor;

public class DepoArmServo extends HwServo {
    public enum ArmState {
        LOW_BASKET,
        HIGH_BASKET,
        HIGH_RUNG,
        NEUTRAL,
        TRANSFER,
        SPECIMEN_INTAKE,
        GIVE_TO_HUMAN_PLAYER,
    }

    private ArmState currentState = ArmState.NEUTRAL;
    private final HwVoltageSensor depoArmVoltage;

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @throws IllegalArgumentException exception
     */
    public DepoArmServo(HardwareMap hardwareMap, String id, HwVoltageSensor depoArmVoltage) throws IllegalArgumentException {
        super(hardwareMap, id);
        this.depoArmVoltage = depoArmVoltage;
    }

    public DepoArmServo(HardwareMap hardwareMap, String id, ArmState armState, HwVoltageSensor depoArmVoltage) throws IllegalArgumentException {
        super(hardwareMap, id);
        this.depoArmVoltage = depoArmVoltage;
        setCurrentState(armState);
        setInitialPosition(armStateToPosition(armState));
    }

    public DepoArmServo(HardwareMap hardwareMap, String id, ArmState armState, float initialPosition, HwVoltageSensor depoArmVoltage) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
        currentState = armState;
        this.depoArmVoltage = depoArmVoltage;
    }

    public void setCurrentState(ArmState currentState) {
        this.currentState = currentState;
        float set = armStateToPosition(currentState);

        if (set != -1f) {
            setPosition(set);
        }
    }

    public float armStateToPosition(ArmState currentState) {
        if (currentState == ArmState.LOW_BASKET || currentState == ArmState.HIGH_BASKET) {
            return ITDConstants.DEPO_ARM_HIGH_BASKET;
        } else if (currentState == ArmState.SPECIMEN_INTAKE || currentState == ArmState.GIVE_TO_HUMAN_PLAYER) {
            return ITDConstants.DEPO_ARM_SPECIMEN_INTAKE;
        } else if (currentState == ArmState.TRANSFER) {
            return ITDConstants.DEPO_ARM_TRANSFER;
        } else if (currentState == ArmState.NEUTRAL) {
            return ITDConstants.DEPO_ARM_NEUTRAL;
        } else if (currentState == ArmState.HIGH_RUNG){
            return ITDConstants.DEPO_ARM_HIGH_RUNG;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(ArmState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public ArmState getCurrentState() {
        return currentState;
    }

    public static String armStateToString(ArmState armState) {
        return armState.name();
    }

    public String armStateToString() {
        return armStateToString(currentState);
    }

    public void specDepoDownInitial() {
        setCurrentState(ArmState.HIGH_RUNG, ITDConstants.DOWN_RUNG_ARM_INITIAL);
    }

    public void specDepoDownFinal() {
        setCurrentState(ArmState.HIGH_RUNG, ITDConstants.DOWN_RUNG_ARM_FINAL);
    }

    public boolean pastMGNs() {
        return depoArmVoltage.getVoltage() > ITDConstants.VOLTAGE_DEPO_ARM_PAST_MGNS;
    }

    public boolean atBasketDepo() {
        return depoArmVoltage.getVoltage() > ITDConstants.VOLTAGE_DEPO_ARM_BASKET_DEPO;
    }

    public boolean atSpecIntake() {
        return depoArmVoltage.getVoltage() > ITDConstants.VOLTAGE_DEPO_ARM_SPEC_INTAKE;
    }
}
