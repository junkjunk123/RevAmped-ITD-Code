package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class IntakeFlipperServo extends HwServo {
    public enum IntakeState {
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES
    }

    private IntakeState currentState = IntakeState.TRANSFER;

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

    public void setCurrentState(IntakeState state) {
        this.currentState = state;

        if (state == IntakeState.TRANSFER) {
            setPosition(ITDConstants.INTAKE_FLIPPER_UP);
        } else if (state == IntakeState.INTAKE) {
            setPosition(ITDConstants.INTAKE_FLIPPER_COLLECT);
        } else if (state == IntakeState.EDGE_SAMPLES) {
            setPosition(ITDConstants.INTAKE_FLIPPER_EDGE_SAMPLES);
        }
    }

    public IntakeState getCurrentState() {
        return currentState;
    }
}
