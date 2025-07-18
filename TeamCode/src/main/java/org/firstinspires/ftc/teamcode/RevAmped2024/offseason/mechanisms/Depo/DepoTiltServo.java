package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Depo;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Constants;

import revAmped.components.Hardware.HwServo2;

public class DepoTiltServo extends HwServo2 {
    public DepoTiltServo(HardwareMap hardwareMap, String id, boolean setPosition) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, TiltState.TRANSFER, ServoBrand.AXON_MAX);
    }

    public DepoTiltServo(HardwareMap hardwareMap, String id, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition, TiltState.TRANSFER, ServoBrand.AXON_MAX);
    }

    public enum TiltState implements HwServo2.ServoState {
        TRANSFER(Constants.DEPO_ARM_TRANSFER),
        BASKET_DEPO(Constants.DEPO_ARM_BASKET_DEPO),
        SPEC_INTAKE(Constants.DEPO_ARM_SPEC_INTAKE),
        SPEC_DEPO(Constants.DEPO_ARM_SPEC_DEPO);

        float position;

        TiltState(float position) {
            this.position = position;
        }

        @Override
        public float getPosition() {
            return position;
        }
    }

    public void setCurrentState(TiltState state) {
        super.setCurrentState(state);
    }

    public void setCurrentState(TiltState state, float position) {
        super.setCurrentState(state, position);
    }

    @Override
    public TiltState getCurrentState() {
        return (TiltState) super.getCurrentState();
    }

    @Override
    public TiltState getInitialState() {
        return (TiltState) super.getInitialState();
    }

    public boolean reached(TiltState[] servoState) {
        return super.reached(servoState);
    }
}
