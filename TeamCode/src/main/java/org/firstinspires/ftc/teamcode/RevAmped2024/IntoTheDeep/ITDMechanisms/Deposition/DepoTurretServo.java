package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwAnalogEncoder;
import revAmped.components.Hardware.HwServo;

public class DepoTurretServo extends HwServo {
    public enum TurretState {
        NEUTRAL,
        GYRO_RUNG,
        GYRO_SPECIMEN_INTAKE,
        AUTO_SPECIMEN_INTAKE,
        AUTO_RUNG,
        AUTO_BASKET,
        GYRO_BASKET
    }
    private TurretState currentState;
    private final HwAnalogEncoder turretVoltage;
    private boolean currentlyAtNeutral = true;

    public DepoTurretServo(HardwareMap hardwareMap, String id, HwAnalogEncoder turretVoltage) {
        super(hardwareMap, id);
        this.turretVoltage = turretVoltage;
    }

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @param initialPosition starting servo position
     * @throws IllegalArgumentException exception
     */

    public DepoTurretServo(HardwareMap hardwareMap, String id, float initialPosition, HwAnalogEncoder turretVoltage) {
        super(hardwareMap, id, initialPosition);
        this.turretVoltage = turretVoltage;
    }

    public DepoTurretServo(HardwareMap hardwareMap, String id, float initialPosition, TurretState turretState, HwAnalogEncoder turretVoltage) {
        super(hardwareMap, id, initialPosition);
        this.currentState = turretState;
        this.turretVoltage = turretVoltage;
    }

    public TurretState getCurrentState() {
        return currentState;
    }

    public void setCurrentState(TurretState currentState) {
        this.currentState = currentState;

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
            currentlyAtNeutral = turretVoltage.getVoltage() < ITDConstants.VOLTAGE_DEPO_TURRET_REST_MAX && turretVoltage.getVoltage() > ITDConstants.VOLTAGE_DEPO_TURRET_REST_MIN;
        }

        return currentlyAtNeutral;
    }

    public float timeToNeutral() {
        return (getPosition() - ITDConstants.DEPO_TURRET_SAFE_POSITION)*255/15;
    }

    @Override
    public void update() {
        turretVoltage.update();
        super.update();
    }

    @NonNull
    @Override
    public String toString() {
        return "depoTurret";
    }
}
