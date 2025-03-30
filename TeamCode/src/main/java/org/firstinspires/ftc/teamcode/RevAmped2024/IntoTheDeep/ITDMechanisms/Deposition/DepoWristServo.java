package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;

public class DepoWristServo extends HwServo2 {
    public enum WristState implements ServoState {
        LEFT_BASKET,
        LEFT_RUNG,
        RIGHT_BASKET,
        RIGHT_RUNG,
        HIGH_RUNG,
        BASKET,
        TRANSFER,
        GYRO_BASKET,
        GYRO_RUNG_DOWN,
        GYRO_RUNG_UP,
        DOWN_CLIP,
        GYRO_SPECIMEN_INTAKE;

        @Override
        public float getPosition() {
            if (this == WristState.RIGHT_BASKET) {
                return ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_BASKET;
            } else if (this == WristState.LEFT_BASKET) {
                return ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_BASKET;
            } else if (this == WristState.TRANSFER || this == WristState.GYRO_RUNG_DOWN || this == WristState.DOWN_CLIP) {
                return ITDConstants.DEPO_WRIST_TRANSFER;
            } else if (this == WristState.HIGH_RUNG || this == WristState.GYRO_RUNG_UP || this == WristState.GYRO_SPECIMEN_INTAKE) {
                return ITDConstants.WRIST_SPECIMEN_INTAKE;
            } else if (this == WristState.BASKET || this == WristState.GYRO_BASKET) {
                return ITDConstants.DEPO_WRIST_BASKET;
            } else {
                return -1f;
            }
        }
    }

    public DepoWristServo(HardwareMap hardwareMap, String id, boolean setPosition, WristState initialState) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState);
    }

    public WristState getCurrentState() {
        return (WristState) super.getCurrentState();
    }

    public void setCurrentState(WristState currentState) {
        super.setCurrentState(currentState);
    }

    public void setCurrentState(WristState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    @Override
    public WristState getInitialState() {
        return (WristState) super.getInitialState();
    }

    @NonNull
    @Override
    public String toString() {
        return "depoWrist";
    }
}
