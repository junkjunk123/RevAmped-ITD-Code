package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class DepoWristServo extends HwServo {
    private final PinpointGyro pinpoint;

    public enum WristState {
        LEFT_BASKET,
        LEFT_RUNG,
        RIGHT_BASKET,
        RIGHT_RUNG,
        HIGH_RUNG,
        BASKET,
        TRANSFER,
        GYRO_BASKET,
        GYRO_RUNG,
        DOWN_CLIP
    }

    private WristState currentState = WristState.TRANSFER;

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @param initialPosition starting servo position
     * @throws IllegalArgumentException exception
     */
    public DepoWristServo(HardwareMap hardwareMap, String id, float initialPosition, PinpointGyro pinpoint) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
        this.pinpoint = pinpoint;
    }

    public WristState getCurrentState() {
        return currentState;
    }

    public void setCurrentState(WristState currentState) {
        this.currentState = currentState;

        if (currentState == WristState.RIGHT_BASKET) {
            setPosition(ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_BASKET);
        } else if (currentState == WristState.LEFT_BASKET) {
            setPosition(ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_BASKET);
        } else if (currentState == WristState.RIGHT_RUNG) {
            setPosition(ITDConstants.DEPO_WRIST_RIGHT_DIAGONAL_RUNG);
        } else if (currentState == WristState.LEFT_RUNG) {
            setPosition(ITDConstants.DEPO_WRIST_LEFT_DIAGONAL_RUNG);
        } else if (currentState == WristState.TRANSFER) {
            setPosition(ITDConstants.DEPO_WRIST_TRANSFER);
        } else if (currentState == WristState.BASKET) {
            setPosition(ITDConstants.DEPO_WRIST_BASKET);
        } else if (currentState == WristState.HIGH_RUNG) {
            setPosition(ITDConstants.DEPO_WRIST_RUNG);
        } else if (currentState == WristState.DOWN_CLIP) {
            setPosition(ITDConstants.WRIST_DOWN_CLIP_POSITION);
        }
    }

    public void setCurrentState(WristState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public void update(boolean useTurret) {
        if (!useTurret) {
            if (currentState == WristState.GYRO_BASKET) {
                float pos = (float) pinpoint.findWristPosition(true);
                if (pos != -1) {
                    setPosition(pos);
                } else {
                    setPosition(ITDConstants.DEPO_WRIST_BASKET);
                }
            } else if (currentState == WristState.GYRO_RUNG) {
            /*
            float pos = (float) pinpoint.findWristPosition(false);
            if (pos != -1) {
                setPosition(pos);
            } else {
                setPosition(ITDConstants.DEPO_WRIST_RUNG);
            }
             */
            }
        }
    }

    public static String wristStateToString(WristState state) {
        return state.name();
    }

    public String wristStateToString() {
        return wristStateToString(currentState);
    }
}
