package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;

public class IntakeFourbarArmServo extends HwServo2 {
    public enum IntakeArmState implements ServoState {
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES,
        MIDDLE;

        @Override
        public String getName() {
            return this.name();
        }
        @Override
        public float getPosition() {
            if (this == INTAKE) {
                return ITDConstants.INTAKE_ARM_COLLECT;
            } else if (this == TRANSFER) {
                return ITDConstants.INTAKE_ARM_UP;
            } else if (this == EDGE_SAMPLES) {
                return ITDConstants.INTAKE_ARM_EDGE_SAMPLES;
            } else if (this == MIDDLE) {
                return ITDConstants.INTAKE_ARM_MIDDLE;
            } else {
                return -1f;
            }
        }
    }

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id, true);
    }

    public void setCurrentState(IntakeArmState state) {
        super.setCurrentState(state);
    }

    public void setCurrentState(IntakeArmState currentState, float position) {
        super.setCurrentState(currentState, position);
    }

    public IntakeArmState getCurrentState() {
        return (IntakeArmState) super.getCurrentState();
    }

    @NonNull
    @Override
    public String toString() {
        return "IntakeArm";
    }

    @Override
    public IntakeArmState getInitialState() {
        return IntakeArmState.TRANSFER;
    }

}
