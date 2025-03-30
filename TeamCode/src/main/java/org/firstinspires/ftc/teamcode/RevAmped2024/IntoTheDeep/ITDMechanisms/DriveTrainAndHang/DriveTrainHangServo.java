package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang;
import androidx.annotation.NonNull;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;

public class DriveTrainHangServo extends HwServo2 {
    protected DriveTrainHangServo(HardwareMap hardwareMap, String id, boolean setPosition) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition);
    }

    public enum DTHangState implements ServoState {
        LATCHED,
        PULLING,
        UNLATCHED;

        @Override
        public String getName() {
            return this.name();
        }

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

        public DriveTrainHangServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
            super(hardwareMap, id,true);
        }

        public DTHangState getCurrentState() {
            return (DTHangState) currentState;
        }

    @Override
    protected ServoState getInitialState() {
        return null;
    }

    public void setCurrentState(DTHangState currentState) {
            super.setCurrentState(currentState);
        }

        private float DTHangStateToPosition(DTHangState state) {
            if (state == DTHangState.LATCHED) {
                return ITDConstants.DTHANGSERVO_CLOSED;
            } else if (state == DTHangState.PULLING) {
                return ITDConstants.DTHANGSERVO_FULLY_CLOSED;
            } else if (state == DTHangState.UNLATCHED) {
                return ITDConstants.DTHANGSERVO_UNLATCHED;
            } else {
                return -1f;
            }
        }

        @NonNull
        @Override
        public String toString() {
            return "HangServo";
        }
        }



