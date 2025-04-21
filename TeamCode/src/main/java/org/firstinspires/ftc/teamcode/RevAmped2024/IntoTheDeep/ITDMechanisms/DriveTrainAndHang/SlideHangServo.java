package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;

public class SlideHangServo extends HwServo {
    public enum SlideHangState {
        ACTIVE,
        INACTIVE
    }
    private SlideHangState currentState = SlideHangState.INACTIVE;

    public SlideHangServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }

    public SlideHangState getCurrentState() {
        return currentState;
    }

    public void setCurrentState(SlideHangState currentState) {
        this.currentState = currentState;
        float set = SlideHangStateToPosition(currentState);

        if (set != -1f) {
            setPosition(set);
        }
    }

    private float SlideHangStateToPosition(SlideHangState state) {
        if (state == SlideHangState.ACTIVE) {
            return ITDConstants.SLIDEHANGSERVO_ACTIVE;
        } else if (state == SlideHangState.INACTIVE) {
            return ITDConstants.SLIDEHANGSERVO_INACTIVE;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(SlideHangState currentState, float pos) {
        this.currentState = currentState;
        setPosition(pos);
    }

    @NonNull
    @Override
    public String toString() {
        return "SlideHangServo";
    }
}
