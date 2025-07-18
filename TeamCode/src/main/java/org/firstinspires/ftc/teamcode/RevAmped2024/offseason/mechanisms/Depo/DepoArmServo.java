package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Depo;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Constants;

import revAmped.components.Hardware.HwServo2;

public class DepoArmServo extends HwServo2 {
    public DepoArmServo(HardwareMap hardwareMap, String id, boolean setPosition) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, ArmState.TRANSFER, ServoBrand.AXON_MAX);
    }

    public DepoArmServo(HardwareMap hardwareMap, String id, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition, ArmState.TRANSFER, ServoBrand.AXON_MAX);
    }

    public enum ArmState implements HwServo2.ServoState {
        TRANSFER(Constants.DEPO_ARM_TRANSFER),
        BASKET_DEPO(Constants.DEPO_ARM_BASKET_DEPO),
        SPEC_INTAKE(Constants.DEPO_ARM_SPEC_INTAKE),
        SPEC_DEPO(Constants.DEPO_ARM_SPEC_DEPO);

        float position;

        ArmState(float position) {
            this.position = position;
        }

        @Override
        public float getPosition() {
            return position;
        }
    }

    public void setCurrentState(ArmState state) {
        super.setCurrentState(state);
    }

    public void setCurrentState(ArmState state, float position) {
        super.setCurrentState(state, position);
    }

    @Override
    public ArmState getCurrentState() {
        return (ArmState) super.getCurrentState();
    }

    @Override
    public ArmState getInitialState() {
        return (ArmState) super.getInitialState();
    }

    public boolean reached(ArmState[] servoState) {
        return super.reached(servoState);
    }
}
