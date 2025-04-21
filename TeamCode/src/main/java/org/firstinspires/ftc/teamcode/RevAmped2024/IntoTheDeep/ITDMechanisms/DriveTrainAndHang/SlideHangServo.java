package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;

public class SlideHangServo extends HwServo2 {
    public enum SlideHangState implements ServoState{
        ACTIVE,
        INACTIVE;

        @Override
        public float getPosition() {
            if (this == SlideHangState.ACTIVE) {
                return ITDConstants.SLIDEHANGSERVO_ACTIVE;
            } else if (this == SlideHangState.INACTIVE) {
                return ITDConstants.SLIDEHANGSERVO_INACTIVE;
            } else {
                return -1f;
            }
        }
    }

    public SlideHangServo(HardwareMap hardwareMap, String id, boolean setPosition, SlideHangState initialState) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState);
    }

    public SlideHangServo(HardwareMap hardwareMap, String id, float setPosition, SlideHangState initialState) throws IllegalArgumentException {
        super(hardwareMap, id, setPosition, initialState);
    }

    public SlideHangState getCurrentState() {
        return (SlideHangState) super.getCurrentState();
    }

    public SlideHangState getInitialState() {
        return (SlideHangState) super.getInitialState();
    }

    public void setCurrentState(SlideHangState currentState) {
        super.setCurrentState(currentState);
    }

    public void setCurrentState(SlideHangState currentState, float pos) {
        super.setCurrentState(currentState, pos);
    }

    @NonNull
    @Override
    public String toString() {
        return "SlideHangServo";
    }
}
