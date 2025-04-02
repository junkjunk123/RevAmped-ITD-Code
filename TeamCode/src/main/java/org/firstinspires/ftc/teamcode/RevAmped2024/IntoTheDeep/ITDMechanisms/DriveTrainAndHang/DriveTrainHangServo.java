package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang;
import androidx.annotation.NonNull;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;

public class DriveTrainHangServo extends HwServo2 {
    protected DriveTrainHangServo(HardwareMap hardwareMap, String id, boolean setPosition, DTHangState initialState) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState);
    }

    public enum DTHangState implements ServoState {
        LATCHED,
        PULLING,
        UNLATCHED;

        @Override
        public float getPosition() {
            if (this == LATCHED) {
                return ITDConstants.DTHANGSERVO_CLOSED;
            } else if (this == PULLING) {
                return ITDConstants.DTHANGSERVO_FULLY_CLOSED;
            } else if (this == UNLATCHED) {
                return ITDConstants.DTHANGSERVO_UNLATCHED;
            } else {
                return -1f;
            }
        }
    }

    public DTHangState getCurrentState() {
        return (DTHangState) currentState;
    }

    @Override
    public DTHangState getInitialState() {
        return (DTHangState) super.getInitialState();
    }

    public void setCurrentState(DTHangState currentState) {
        super.setCurrentState(currentState);
    }

    public void setCurrentState(DTHangState currentState, float initialPosition) {
        super.setCurrentState(currentState, initialPosition);
    }

    @NonNull
    @Override
    public String toString() {
        return "HangServo";
    }
}