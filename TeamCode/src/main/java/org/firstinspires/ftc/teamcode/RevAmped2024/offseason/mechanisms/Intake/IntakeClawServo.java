package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Constants;

import revAmped.components.Hardware.HwAnalogEncoder;
import revAmped.components.Hardware.HwServo2;
import revAmped.components.Hardware.HwServoWithVoltage;

public class IntakeClawServo extends HwServoWithVoltage {
    public enum ClawState implements ServoState {
        OPEN (Constants.DEPO_CLAW_OPEN),
        CLOSE (Constants.DEPO_CLAW_CLOSE),
        FULL_CLOSE(Constants.DEPO_CLAW_FULL_CLOSED);

        float position;
        
        ClawState(float position) {
            this.position = position;    
        }
        
        @Override
        public float getPosition() {
            return position;
        }
    }

    public enum ClawVoltageState implements ServoVoltageState {
        CLOSED_NO_SAMPLE(true, Constants.CLAW_EMPTY_VOLTAGE, new ServoState[]{ClawState.FULL_CLOSE});

        boolean isGreater;
        double voltage;
        ServoState[] state;

        ClawVoltageState(boolean isGreater, double voltage, ServoState[] state) {
            this.isGreater = isGreater;
            this.voltage = voltage;
            this.state = state;
        }

        @Override
        public boolean isGreater() {
            return false;
        }

        @Override
        public ClawState[] getState() {
            return new ClawState[] {};
        }

        @Override
        public double getVoltage() {
            return 0;
        }
    }
    
    public IntakeClawServo(HardwareMap hardwareMap, String id, String encoderID, boolean setPosition) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, ClawState.OPEN, new HwAnalogEncoder(hardwareMap, encoderID), ServoBrand.AXON_MINI);
    }

    public IntakeClawServo(HardwareMap hardwareMap, String id, String encoderID, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition, ClawState.OPEN, new HwAnalogEncoder(hardwareMap, encoderID), ServoBrand.AXON_MINI);
    }

    public void setCurrentState(IntakeClawServo.ClawState state) {
        super.setCurrentState(state);
    }

    public void setCurrentState(IntakeClawServo.ClawState state, float position) {
        super.setCurrentState(state, position);
    }

    @Override
    public IntakeClawServo.ClawState getCurrentState() {
        return (IntakeClawServo.ClawState) super.getCurrentState();
    }

    @Override
    public IntakeClawServo.ClawState getInitialState() {
        return (IntakeClawServo.ClawState) super.getInitialState();
    }

    public boolean reached(ClawVoltageState servoVoltageState) {
        return super.reached(servoVoltageState);
    }

    public void open() {
        setCurrentState(ClawState.OPEN);
    }

    public void close() {
        setCurrentState(ClawState.CLOSE);
    }
}
