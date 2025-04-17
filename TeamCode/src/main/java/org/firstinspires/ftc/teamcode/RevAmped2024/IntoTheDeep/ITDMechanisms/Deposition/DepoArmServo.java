package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwAnalogEncoder;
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
        HIGH_BASKET_AUTO
    }

    private ArmState currentState = ArmState.TRANSFER;
    private final HwAnalogEncoder depoArmVoltage;
    private boolean reached = true;
    private boolean pastMGNS = false;
    private boolean belowMGNS = false;
    private boolean bucketFull = false;

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @throws IllegalArgumentException exception
     */
    public DepoArmServo(HardwareMap hardwareMap, String id, HwAnalogEncoder depoArmVoltage) throws IllegalArgumentException {
        super(hardwareMap, id);
        this.depoArmVoltage = depoArmVoltage;
    }

    public DepoArmServo(HardwareMap hardwareMap, String id, ArmState armState, HwAnalogEncoder depoArmVoltage) throws IllegalArgumentException {
        super(hardwareMap, id);
        this.depoArmVoltage = depoArmVoltage;
        setCurrentState(armState);
        setInitialPosition(armStateToPosition(armState));
    }

    public DepoArmServo(HardwareMap hardwareMap, String id, ArmState armState, float initialPosition, HwAnalogEncoder depoArmVoltage) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
        currentState = armState;
        this.depoArmVoltage = depoArmVoltage;
    }

    public void setCurrentState(ArmState currentState) {
        float set = armStateToPosition(currentState);

        if (getPosition() != set && !(isExteriorState(this.currentState) && isExteriorState(currentState))) {
            pastMGNS = false;
        }

        if (getPosition() != set && isExteriorState(this.currentState) && !isExteriorState(currentState)) {
            belowMGNS = false;
        }

        if (currentState != this.currentState) {
            reached = false;
        }

        this.currentState = currentState;

        if (set != -1f) {
            setPosition(set);
        }
    }

    public float armStateToPosition(ArmState currentState) {
        if (currentState == ArmState.LOW_BASKET || currentState == ArmState.HIGH_BASKET) {
            if (!bucketFull) {
                return ITDConstants.DEPO_ARM_HIGH_BASKET;
            } else {
                return ITDConstants.DEPO_ARM_BASKET_FULL;
            }
        } else if (currentState == ArmState.SPECIMEN_INTAKE || currentState == ArmState.GIVE_TO_HUMAN_PLAYER) {
            return ITDConstants.DEPO_ARM_SPECIMEN_INTAKE;
        } else if (currentState == ArmState.TRANSFER) {
            return ITDConstants.DEPO_ARM_TRANSFER;
        } else if (currentState == ArmState.NEUTRAL) {
            return ITDConstants.DEPO_ARM_NEUTRAL;
        } else if (currentState == ArmState.HIGH_RUNG){
            return ITDConstants.DEPO_ARM_HIGH_RUNG;
        } else if (currentState == ArmState.HIGH_BASKET_AUTO) {
            return ITDConstants.DEPO_ARM_BASKET_AUTO;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(ArmState currentState, float position) {
        if (getPosition() != position && !(isExteriorState(this.currentState) && isExteriorState(currentState))) {
            pastMGNS = false;
        }
        if (getPosition() != position && isExteriorState(this.currentState) && !isExteriorState(currentState)) {
            belowMGNS = false;
        }

        if (currentState != this.currentState) {
            reached = false;
        }

        this.currentState = currentState;
        setPosition(position);
    }

    public ArmState getCurrentState() {
        return currentState;
    }

    @Override
    public void setPosition(float position) {
        if (getPosition() != position) {
            reached = false;
        }

        super.setPosition(position);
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

    public boolean pastMGNsForWrist() {
        if (pastMGNS) {
            return true;
        } else {
            pastMGNS = depoArmVoltage.getVoltage() <= ITDConstants.VOLTAGE_DEPO_ARM_BASKET_DEPO_FOR_WRIST;
        }

        return pastMGNS;
    }

    public boolean atBasketDepoForWrist() {
        if (currentState != ArmState.LOW_BASKET && currentState != ArmState.HIGH_BASKET) {
            return false;
        } else if (reached) {
            return true;
        } else {
            double voltage = depoArmVoltage.getVoltage();
            reached = voltage <= ITDConstants.VOLTAGE_DEPO_ARM_BASKET_DEPO_FOR_WRIST && voltage > ITDConstants.VOLTAGE_DEPO_ARM_BASKET_DEPO_FOR_WRIST_MIN;
        }

        return reached;
    }

    public boolean isExteriorState(ArmState state) {
        if (state == ArmState.LOW_BASKET || state == ArmState.HIGH_BASKET || state == ArmState.HIGH_RUNG || state == ArmState.SPECIMEN_INTAKE
            || state == ArmState.GIVE_TO_HUMAN_PLAYER) {
            return true;
        }

        return false;
    }

    public boolean isExteriorState() {
        return isExteriorState(currentState);
    }

    public boolean atSpecIntakeForTurret() {
        if (currentState != ArmState.SPECIMEN_INTAKE) {
            return false;
        } else if (reached) {
            return true;
        } else {
            reached = depoArmVoltage.getVoltage() < ITDConstants.VOLTAGE_DEPO_ARM_SPEC_INTAKE;
        }

        return reached;
    }

    public boolean atBasketDepoForTurret() {
        if (currentState != ArmState.HIGH_BASKET_AUTO) {
            return false;
        } else if (reached) {
            return true;
        } else {
            reached = depoArmVoltage.getVoltage() <= ITDConstants.VOLTAGE_DEPO_ARM_AUTO_TURRET;
        }

        return reached;
    }

    public boolean belowBasketDepoForClaw() {
        if (currentState != ArmState.NEUTRAL && currentState != ArmState.TRANSFER) {
            return false;
        } else if (reached) {
            return true;
        } else {
            reached = depoArmVoltage.getVoltage() >= ITDConstants.VOLTAGE_DEPO_ARM_AUTO_TURRET;
        }

        return reached;
    }

    public boolean belowMGNS() {
        if (isExteriorState()) {
            belowMGNS = false;
            return false;
        } else if (belowMGNS) {
            return true;
        } else {
            belowMGNS = depoArmVoltage.getVoltage() >= ITDConstants.VOLTAGE_DEPO_ARM_BELOW_MGNS;
        }

        return belowMGNS;
    }

    @Override
    public void update() {
        depoArmVoltage.update();
        super.update();
    }

    public double getVoltage() {
        return depoArmVoltage.getVoltage();
    }

    public void setBucketFull(boolean bucketFull) {
        this.bucketFull = bucketFull;
    }

    public void toggleBucketFull() {
        bucketFull = !bucketFull;
    }

    public boolean isBucketFull() {
        return bucketFull;
    }

    @NonNull
    @Override
    public String toString() {
        return "depoArm";
    }
}
