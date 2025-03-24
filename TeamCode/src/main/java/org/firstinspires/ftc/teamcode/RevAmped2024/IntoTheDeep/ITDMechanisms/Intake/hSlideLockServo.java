package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.Hardware.HwServo;

public class hSlideLockServo extends HwServo {
    public enum LockState {
        DOWN,
        UP,
        DOWN_SLIDES_OUT
    }

    private LockState currentState = LockState.DOWN;

    public hSlideLockServo(HardwareMap hardwareMap, String id) throws IllegalArgumentException {
        super(hardwareMap, id);
    }
    public hSlideLockServo(HardwareMap hardwareMap, String id, LockState lockState) throws IllegalArgumentException {
        super(hardwareMap, id);
        setCurrentState(lockState);
        setInitialPosition(lockStateToPosition(lockState));
    }

    public void setCurrentState(LockState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public void setCurrentState(LockState currentState) {
        this.currentState = currentState;
        float set = lockStateToPosition(currentState);

        if (set != -1f) {
            setPosition(lockStateToPosition(currentState));
        }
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
        return currentState;
    }

    public static String lockStateToString(LockState state) {
        return state.name();
    }

    public String lockStateToString() {
        return lockStateToString(currentState);
    }

    @NonNull
    @Override
    public String toString() {
        return "HslideLock";
    }
}
