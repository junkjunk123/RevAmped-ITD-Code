package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwAnalogEncoder;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;
import revAmped.components.Hardware.HwServoWithVoltage;

public class DepoTurretServo extends HwServoWithVoltage {
    public DepoTurretServo(HardwareMap hardwareMap, String id, boolean setPosition, TurretState initialState, HwAnalogEncoder voltage) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState, voltage);
    }

    public DepoTurretServo(HardwareMap hardwareMap, String id, float setPosition, TurretState initialState, HwAnalogEncoder voltage) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState, voltage);
    }

    public enum TurretState implements ServoState {
        NEUTRAL,
        GYRO_RUNG,
        GYRO_SPECIMEN_INTAKE,
        AUTO_SPECIMEN_INTAKE,
        AUTO_RUNG,
        AUTO_BASKET,
        GYRO_BASKET;

        @Override
        public float getPosition() {
            if (this == TurretState.AUTO_BASKET) {
                return ITDConstants.DEPO_TURRET_AUTO_BASKET;
            } else if (this == TurretState.NEUTRAL) {
                return ITDConstants.DEPO_TURRET_NEUTRAL;
            } else if (this == TurretState.AUTO_RUNG) {
                return ITDConstants.DEPO_TURRET_AUTO_RUNG;
            } else if (this == TurretState.AUTO_SPECIMEN_INTAKE) {
                return ITDConstants.DEPO_TURRET_AUTO_SPECIMEN_INTAKE;
            }

            return -1f;
        }
    }

    public enum TurretVoltageState implements ServoVoltageState {
        AT_NEUTRAL;

        @Override
        public boolean reached(double voltage) {
            return voltage >= ITDConstants.VOLTAGE_DEPO_TURRET_REST_MAX && voltage < ITDConstants.VOLTAGE_DEPO_TURRET_REST_MIN;
        }

        @Override
        public TurretState[] getState() {
            if (this == AT_NEUTRAL) {
                return new TurretState[] {TurretState.NEUTRAL};
            }

            return null;
        }
    }

    public void setCurrentState(TurretState currentState) {
        super.setCurrentState(currentState);
    }

    public void setCurrentState(TurretState currentState, float position) {
        super.setCurrentState(currentState, position);
    }

    @Override
    protected TurretState getCurrentState() {
        return (TurretState) super.getCurrentState();
    }

    @Override
    protected void initHashMap() {
        reachedMap.put(TurretVoltageState.AT_NEUTRAL, false);
    }

    public float timeToNeutral() {
        return (getPosition() - ITDConstants.DEPO_TURRET_SAFE_POSITION)*255/15;
    }

    @NonNull
    @Override
    public String toString() {
        return "depoTurret";
    }
}
