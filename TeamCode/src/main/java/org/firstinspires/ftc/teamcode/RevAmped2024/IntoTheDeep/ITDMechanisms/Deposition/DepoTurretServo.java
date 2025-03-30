package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwAnalogEncoder;
import revAmped.components.Hardware.HwServoWithVoltage;

public class DepoTurretServo extends HwServoWithVoltage {
    public enum TurretState implements ServoState {
        NEUTRAL,
        GYRO_RUNG,
        GYRO_SPECIMEN_INTAKE,
        AUTO_SPECIMEN_INTAKE,
        AUTO_RUNG,
        GYRO_BASKET,
        AUTO_BASKET;

        @Override
        public float getPosition() {
            if (this == DepoTurretServo.TurretState.NEUTRAL) {
                return ITDConstants.DEPO_TURRET_NEUTRAL;
            } else if (this == TurretState.AUTO_SPECIMEN_INTAKE) {
                return ITDConstants.DEPO_TURRET_AUTO_SPECIMEN_INTAKE;
            } else if (this == TurretState.AUTO_BASKET) {
                return ITDConstants.DEPO_TURRET_AUTO_BASKET;
            } else {
                return -1f;
            }
        }
    }

    public enum TurretVoltageState implements ServoVoltageState {
        AT_NEUTRAL;

        @Override
        public boolean reached(double voltage) {
            if (this == AT_NEUTRAL) {
                return voltage > ITDConstants.VOLTAGE_DEPO_TURRET_REST_MAX && voltage < ITDConstants.VOLTAGE_DEPO_TURRET_REST_MIN;
            }

            return true;
        }

        @Override
        public TurretState[] getState() {
            if (this == AT_NEUTRAL) {
                return new TurretState[]{TurretState.NEUTRAL};
            }

            return null;
        }
    }

    public DepoTurretServo(HardwareMap hardwareMap, String id, boolean setPosition, TurretState initialState, HwAnalogEncoder turretVoltage) {
        super(hardwareMap, id, setPosition, initialState, turretVoltage);
    }


    @Override
    protected void initHashMap() {
        reachedMap.put(TurretVoltageState.AT_NEUTRAL, true);
    }

    @Override
    public TurretState getInitialState() {
        return (TurretState) super.getInitialState();
    }

    public TurretState getCurrentState() {
        return (TurretState) super.getCurrentState();
    }

    public void setCurrentState(TurretState currentState) {
        super.setCurrentState(currentState);
    }

    public void setCurrentState(TurretState currentState, float position) {
        super.setCurrentState(currentState, position);
    }

    @Override
    public void update() {
        super.update();
    }

    public boolean reached(TurretVoltageState servoVoltageState) {
        return super.reached(servoVoltageState);
    }

    @NonNull
    @Override
    public String toString() {
        return "depoTurret";
    }
}
