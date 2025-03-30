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
        AUTO_BASKET,
        ;

        @Override
        public float getPosition() {
            if (this == DepoTurretServo.TurretState.NEUTRAL || this == TurretState.GYRO_RUNG) {
                return ITDConstants.DEPO_TURRET_NEUTRAL;
            } else if (this == TurretState.GYRO_SPECIMEN_INTAKE || this == TurretState.AUTO_RUNG) {
                return ITDConstants.DEPO_TURRET_AUTO_SPECIMEN_INTAKE;
            } else if (this == TurretState.AUTO_BASKET) {
                return ITDConstants.DEPO_TURRET_AUTO_BASKET;
            } else {
                return -1f;
            }
        }
    }

    private boolean currentlyAtNeutral = true;

    public DepoTurretServo(HardwareMap hardwareMap, String id, HwAnalogEncoder turretVoltage) {
        super(hardwareMap, id, true, TurretState.NEUTRAL, turretVoltage);
    }


    @Override
    protected void initHashMap() {
    }

    @Override
    public ServoState getInitialState() {return (DepoTurretServo.TurretState) super.getInitialState();
    }


    public TurretState getCurrentState() {
        return (TurretState) super.getCurrentState();
    }

    public void setCurrentState(TurretState currentState) {
        super.setCurrentState(currentState);
        currentState = currentState;

        if (currentState != TurretState.NEUTRAL) {
            currentlyAtNeutral = false;
        }

        if (currentState == TurretState.AUTO_BASKET) {
            setPosition(ITDConstants.DEPO_TURRET_AUTO_BASKET);
        } else if (currentState == TurretState.NEUTRAL) {
            setPosition(ITDConstants.DEPO_TURRET_NEUTRAL);
        } else if (currentState == TurretState.AUTO_RUNG) {
            setPosition(ITDConstants.DEPO_TURRET_AUTO_RUNG);
        } else if (currentState == TurretState.AUTO_SPECIMEN_INTAKE) {
            setPosition(ITDConstants.DEPO_TURRET_AUTO_SPECIMEN_INTAKE);
        }
    }

    public void setCurrentState(TurretState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);

        if (currentState != TurretState.NEUTRAL) {
            currentlyAtNeutral = false;
        }
    }

    public boolean reachedRest() {
        if (currentState != TurretState.NEUTRAL) {
            return false;
        } else if (currentlyAtNeutral) {
            return true;
        } else {
            currentlyAtNeutral = super.getVoltage() < ITDConstants.VOLTAGE_DEPO_TURRET_REST_MAX && super.getVoltage() > ITDConstants.VOLTAGE_DEPO_TURRET_REST_MIN;
        }

        return currentlyAtNeutral;
    }

    @Override
    public void update() {
        super.update();
    }

    @NonNull
    @Override
    public String toString() {
        return "depoTurret";
    }
}
