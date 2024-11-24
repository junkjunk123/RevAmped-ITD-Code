package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;

public class hSlideMotor extends HwSlide {
    private final HwServo hslideLock;

    public enum LockState {
        DOWN,
        UP,
        DOWN_SLIDES_OUT
    }
    private LockState state;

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
        }, () -> state = LockState.DOWN);
    }

    public void runToPosition(int position, DelayManager delays) {
        state = LockState.UP;
        hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_UP);

        delays.add(new Delay(200, () -> {
            runToPosition(position);
            delays.add(new Delay(500, () -> {
                state = LockState.DOWN_SLIDES_OUT;
                hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_DOWN);
            }));
        }));
    }

    public LockState getState() {
        return state;
    }
}
