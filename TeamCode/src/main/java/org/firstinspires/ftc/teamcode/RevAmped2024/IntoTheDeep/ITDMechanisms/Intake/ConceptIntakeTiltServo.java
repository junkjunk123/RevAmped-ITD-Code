package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;
import androidx.annotation.NonNull;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import revAmped.components.Hardware.HwServo2;

public class ConceptIntakeTiltServo extends HwServo2 {
    public enum IntakeTiltState implements ServoState {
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
                return ITDConstants.INTAKE_TILT_COLLECT;
            } else if (this == TRANSFER) {
                return ITDConstants.INTAKE_TILT_UP;
            } else if (this == EDGE_SAMPLES) {
                return ITDConstants.INTAKE_TILT_EDGE_SAMPLES;
            } else if (this == MIDDLE) {
                return ITDConstants.INTAKE_TILT_MIDDLE;
            } else {
                return -1f;
            }
        }
    }

    public ConceptIntakeTiltServo(HardwareMap hardwareMap, String id, boolean setPosition) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition);
    }

    @Override
    public IntakeTiltState getInitialState() {
        return IntakeTiltState.TRANSFER;
    }

    public void setCurrentState(IntakeTiltState state) {
        super.setCurrentState(state);
    }

    public void setCurrentState(IntakeTiltState state, float position) {
        super.setCurrentState(state, position);
    }

    public void autoPreloadIntake() {
        setCurrentState(IntakeTiltState.INTAKE, ITDConstants.INTAKE_TILT_AUTO_PRELOAD);
    }

    @Override
    public IntakeTiltState getCurrentState() {
        return (IntakeTiltState) super.getCurrentState();
    }

    public float stateToPos(IntakeTiltState state) {
        return super.stateToPos(state);
    }

    @NonNull
    @Override
    public String toString() {
        return "IntakeTilt";
    }
}
