package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Constants;

import revAmped.components.Hardware.HwServo2;

public class HSlideLockServo extends HwServo2 {
    public enum LockState implements ServoState {
        OPEN(Constants.HSLIDE_LOCK_UP),
        CLOSE(Constants.HSLIDE_LOCK_DOWN);

        final float position;

        LockState(float pos) {
            position = pos;
        }

        public float getPosition() {
            return position;
        }
    }

    public HSlideLockServo(HardwareMap hardwareMap, String id, boolean setPosition) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, LockState.CLOSE, ServoBrand.AXON_MICRO);
    }

    public HSlideLockServo(HardwareMap hardwareMap, String id, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition, LockState.CLOSE, ServoBrand.AXON_MICRO);
    }

    public void setCurrentState(LockState state) {
        super.setCurrentState(state);
    }

    public void setCurrentState(LockState state, float position) {
        super.setCurrentState(state, position);
    }

    @Override
    public LockState getCurrentState() {
        return (LockState) super.getCurrentState();
    }

    @Override
    public LockState getInitialState() {
        return (LockState) super.getInitialState();
    }

    public boolean reached(IntakeArmServo.ArmState[] servoState) {
        return super.reached(servoState);
    }

    public void close() {
        setCurrentState(LockState.CLOSE);
    }

    public void open() {
        setCurrentState(LockState.OPEN);
    }
}
