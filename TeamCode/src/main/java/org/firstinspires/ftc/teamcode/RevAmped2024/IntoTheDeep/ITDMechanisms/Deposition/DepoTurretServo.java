package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class DepoTurretServo extends HwServo {
    public enum TurretState {
        NEUTRAL,
        GYRO_RUNG,
        GYRO_BASKET,
        GYRO_SPECIMEN_INTAKE,
        AUTO_SPECIMEN_INTAKE,
        AUTO_RUNG,
        AUTO_BASKET,
    }
    private TurretState currentState;

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @param initialPosition starting servo position
     * @throws IllegalArgumentException exception
     */
    public DepoTurretServo(HardwareMap hardwareMap, String id, float initialPosition) {
        super(hardwareMap, id, initialPosition);
    }

    public DepoTurretServo(HardwareMap hardwareMap, String id, float initialPosition, TurretState turretState) {
        super(hardwareMap, id, initialPosition);
        this.currentState = turretState;
    }

    public TurretState getCurrentState() {
        return currentState;
    }

    public void setCurrentState(TurretState currentState) {
        this.currentState = currentState;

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
    }
}
