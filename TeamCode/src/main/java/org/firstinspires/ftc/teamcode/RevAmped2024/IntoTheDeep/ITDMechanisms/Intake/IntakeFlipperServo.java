package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class IntakeFlipperServo extends HwServo {
    public enum IntakeFlipperState {
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES,
        WEBCAM_DETECTION
    }

    private IntakeFlipperState currentState = IntakeFlipperState.TRANSFER;

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @param initialPosition starting servo position
     * @throws IllegalArgumentException exception
     */
    public IntakeFlipperServo(HardwareMap hardwareMap, String id, float initialPosition) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
    }

    public void setCurrentState(IntakeFlipperState state) {
        this.currentState = state;

        if (state == IntakeFlipperState.TRANSFER) {
            setPosition(ITDConstants.INTAKE_FLIPPER_UP);
        } else if (state == IntakeFlipperState.INTAKE) {
            setPosition(ITDConstants.INTAKE_FLIPPER_COLLECT);
        } else if (state == IntakeFlipperState.EDGE_SAMPLES) {
            setPosition(ITDConstants.INTAKE_FLIPPER_EDGE_SAMPLES);
        } else if (state == IntakeFlipperState.WEBCAM_DETECTION) {
            setPosition(ITDConstants.AUTO_WEBCAM_FLIPPER_POSITION);
        }
    }

    public void setCurrentState(IntakeFlipperState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public IntakeFlipperState getCurrentState() {
        return currentState;
    }

    public static String intakeFlipperStateToString(IntakeFlipperState state) {
        return state.name();
    }

    public String intakeFlipperStateToString() {
        return intakeFlipperStateToString(currentState);
    }
}
