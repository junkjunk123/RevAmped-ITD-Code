package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import android.telephony.ServiceState;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.Hardware.HwServo2;

public class hSlideLockServo extends HwServo2 {
    public enum LockState implements ServoState {
        DOWN,
        UP,
        DOWN_SLIDES_OUT;

        @Override
        public String getName() {
            return this.name();
        }
        @Override
        public float getPosition() {
            if (this == DOWN) {
                return ITDConstants.HSLIDE_LOCK_DOWN;
            } else if (this == UP) {
                return ITDConstants.HSLIDE_LOCK_UP;
            } else if (this == DOWN_SLIDES_OUT) {
                return ITDConstants.HSLIDES_MAX;
            } else {
                return -1f;
            }
        }
    }

    private LockState currentState = LockState.DOWN;

    public hSlideLockServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id, true);
    }

    public void setCurrentState(LockState currentState, float position) {
        super.setCurrentState(currentState, position);
    }

    public void setCurrentState(LockState currentState) {
            super.setCurrentState(currentState);
    }

    public void open() {
        setCurrentState(LockState.UP);
    }

    public void close() {
        setCurrentState(LockState.DOWN);
    }

    public void downHslidesOut() {
        setCurrentState(LockState.DOWN_SLIDES_OUT);
    }

    public float lockStateToPosition(LockState currentState) {
        if (currentState == LockState.UP) {
            return ITDConstants.HSLIDE_LOCK_UP;
        } else if (currentState == LockState.DOWN || currentState == LockState.DOWN_SLIDES_OUT) {
            return ITDConstants.HSLIDE_LOCK_DOWN;
        } else {
            return -1f;
        }
    }

    public LockState getCurrentState() {
        return (hSlideLockServo.LockState) super.getCurrentState(); }

    public static String lockStateToString(LockState state) {
        return state.name();
    }

    public String lockStateToString() {
        return lockStateToString(currentState);
    }

    @NonNull
    @Override
    public String toString() {
        return "HslideLock"; }

    @Override
    public LockState getInitialState() { return LockState.DOWN; }
}