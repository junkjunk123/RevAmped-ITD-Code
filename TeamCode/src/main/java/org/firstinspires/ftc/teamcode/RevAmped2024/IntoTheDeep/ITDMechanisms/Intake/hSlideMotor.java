package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;
import revAmped.purepursuit.util.Range;

public class hSlideMotor extends HwSlide {
    private final HwServo hslideLock;

    public enum LockState {
        DOWN,
        UP,
        DOWN_SLIDES_OUT
    }
    private LockState currentState = LockState.DOWN;

    public hSlideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch, HwServo hslideLock) {
        super(hardwareMap, id, direction, limitSwitch);
        this.hslideLock = hslideLock;
    }

    public void retract() {
        retract(() -> {
            if (getCurrentPosition() < 25) {
                return -0.8f;
            } else {
                return -1f;
            }
        }, () -> currentState = LockState.DOWN);
    }

    public void retract(Runnable action) {
        retract(-1, () -> {
            currentState = LockState.DOWN; action.run();});
    }

    public void runToPosition(int position, DelayManager delays, DepoClawServo clawServo) {
        int position1 = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);
        double delay = 0;
        boolean waitForLock = false;

        if (currentState == LockState.DOWN) {
            delay = 100;
            waitForLock = true;
        }

        if (clawServo.getCurrentState() != DepoClawServo.ClawState.OPEN) {
            delay = 300;
            clawServo.open();
        }

        if (waitForLock) {
            setCurrentState(LockState.UP);
            delays.add(new Delay(delay, () -> {
                runToPosition(position1);
                delays.add(new Delay(500, () -> setCurrentState(LockState.DOWN_SLIDES_OUT)));
            }));
        } else {
            delays.add(new Delay(delay, () -> {
                runToPosition(position1);
            }));
        }
    }

    public void runToPosition(int position, DelayManager delays) {
        int position1 = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);
        double delay = 0;
        boolean waitForLock = false;

        if (currentState == LockState.DOWN) {
            delay = 100;
            waitForLock = true;
        }

        if (clawServo.getCurrentState() != DepoClawServo.ClawState.OPEN) {
            delay = 300;
            clawServo.open();
        }

        if (waitForLock) {
            setCurrentState(LockState.UP);
            delays.add(new Delay(delay, () -> {
                runToPosition(position1);
                delays.add(new Delay(500, () -> setCurrentState(LockState.DOWN_SLIDES_OUT)));
            }));
        } else {
            delays.add(new Delay(delay, () -> {
                runToPosition(position1);
            }));
        }
    }

    public void hslideInit() {
        if (!limitSwitch.isTouch()) {
            retract(() -> currentState = LockState.DOWN);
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

    public void setCurrentState(LockState state, float position) {
        this.currentState = state;
        hslideLock.setPosition(position);
    }

    public void setCurrentState(LockState state) {
        this.currentState = state;

        if (currentState == LockState.UP) {
            hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_UP);
        } else if (currentState == LockState.DOWN) {
            hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_DOWN);
        } else if (currentState == LockState.DOWN_SLIDES_OUT) {
            hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_DOWN);
        }
    }

    public void runToInches(double inches, DelayManager delays, DepoClawServo clawServo) {
        int ticks = (int) (inches * ITDConstants.TICKS_PER_INCH);
        runToPosition(ticks, delays, clawServo);
    }
}
