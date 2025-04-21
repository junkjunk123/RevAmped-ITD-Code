package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class DepoWristServo extends HwServo {
    public enum WristState {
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
        GYRO_SPECIMEN_INTAKE,
        SPEC_INTAKE
    }

    private WristState currentState = WristState.TRANSFER;

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @throws IllegalArgumentException exception
     */
    public DepoWristServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }

    public DepoWristServo(HardwareMap hardwareMap, String id, WristState depoWrist) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(depoWrist);
        setInitialPosition(wristStateToPosition(depoWrist));
    }

    public DepoWristServo(HardwareMap hardwareMap, String id, WristState wristState, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
        this.currentState = wristState;
    }

    public WristState getCurrentState() {
        return currentState;
    }

    public void setCurrentState(WristState currentState) {
        this.currentState = currentState;
        float set = wristStateToPosition(currentState);

        if (set != -1f) {
            setPosition(wristStateToPosition(currentState));
        }
    }

    public float wristStateToPosition(WristState currentState) {
        if (currentState == WristState.RIGHT_BASKET) {
            return ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_BASKET;
        } else if (currentState == WristState.LEFT_BASKET) {
            return ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_BASKET;
        } else if (currentState == WristState.TRANSFER || currentState == WristState.GYRO_RUNG_DOWN || currentState == WristState.DOWN_CLIP || currentState == WristState.HIGH_RUNG) {
            return ITDConstants.DEPO_WRIST_TRANSFER;
        } else if (currentState == WristState.GYRO_RUNG_UP || currentState == WristState.GYRO_SPECIMEN_INTAKE || currentState == WristState.SPEC_INTAKE) {
            return ITDConstants.WRIST_SPECIMEN_INTAKE;
        } else if (currentState == WristState.BASKET || currentState == WristState.GYRO_BASKET) {
            return ITDConstants.DEPO_WRIST_BASKET;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(WristState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public static String wristStateToString(WristState state) {
        return state.name();
    }

    public String wristStateToString() {
        return wristStateToString(currentState);
    }

    @NonNull
    @Override
    public String toString() {
        return "depoWrist";
    }
}
