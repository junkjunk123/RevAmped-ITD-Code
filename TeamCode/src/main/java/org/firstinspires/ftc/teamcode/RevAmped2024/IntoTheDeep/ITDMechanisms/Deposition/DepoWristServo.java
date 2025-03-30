package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo2;

public class DepoWristServo extends HwServo2 {
    protected DepoWristServo(HardwareMap hardwareMap, String id, boolean setPosition) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition);
    }

    @Override
    protected ServoState getInitialState() {
        return null;
    }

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

        public String getName() {
            return this.name();
        }

        public float getPosition() {
            if (this == LEFT_BASKET) {
                return ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_BASKET;
            } else if (this == LEFT_RUNG) {
                return ITDConstants.WRIST_SPECIMEN_INTAKE;
            } else if (this == RIGHT_BASKET) {
                return ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_BASKET;
            } else if (this == RIGHT_RUNG) {
                return ITDConstants.WRIST_SPECIMEN_INTAKE;
            } else if (this == BASKET) {
                return ITDConstants.DEPO_WRIST_BASKET;
            } else if (this == TRANSFER) {
                return ITDConstants.DEPO_TILT_TRANSFER;
            } else if (this == GYRO_BASKET) {
                return ITDConstants.DEPO_WRIST_BASKET;
            } else if (this == GYRO_RUNG_DOWN) {
                return ITDConstants.DEPO_TILT_TRANSFER;
            } else if (this == GYRO_RUNG_UP) {
                return ITDConstants.WRIST_SPECIMEN_INTAKE;
            } else if (this == DOWN_CLIP) {
                return ITDConstants.DEPO_TILT_TRANSFER;
            } else if (this == GYRO_SPECIMEN_INTAKE) {
                return ITDConstants.WRIST_SPECIMEN_INTAKE;
            } else if (this == HIGH_RUNG) {
                return ITDConstants.WRIST_SPECIMEN_INTAKE;
            } else {
                return -1f;
            }
        }

        private WristState currentState;


        private void setInitialPosition(float position) {
        }


        public WristState getCurrentState() {
            return currentState;
        }

        public void setCurrentState(WristState currentState) {
            this.currentState = currentState;
            float set = getPosition();

        }


        public void setCurrentState(WristState currentState, float position) {
            this.currentState = currentState;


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
}
