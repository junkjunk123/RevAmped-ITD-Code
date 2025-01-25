package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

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

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @throws IllegalArgumentException exception
     */
    public DepoArmServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }

    public DepoArmServo(HardwareMap hardwareMap, String id, ArmState armState) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(armState);
        setInitialPosition(armStateToPosition(armState));
    }

    public DepoArmServo(HardwareMap hardwareMap, String id, ArmState armState, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
        currentState = armState;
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
}
