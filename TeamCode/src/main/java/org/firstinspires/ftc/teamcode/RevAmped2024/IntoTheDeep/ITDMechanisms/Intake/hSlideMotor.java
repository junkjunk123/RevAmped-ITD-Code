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
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideLockServo.LockState;

import java.util.concurrent.locks.Lock;

public class hSlideMotor extends HwSlide {
    private final hSlideLockServo hslideLock;

    public hSlideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch, hSlideLockServo hslideLock) {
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
        }, hslideLock::close);
    }

    public void retract(Runnable action) {
        retract(-1, () -> {
            hslideLock.close();
            action.run();
        });
    }

    public void runToPosition(int position, DelayManager delays, DepoClawServo clawServo) {
        int position1 = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);
        double delay = 0;
        boolean waitForLock = false;

        if (hslideLock.getCurrentState() == LockState.DOWN) {
            delay = 100;
            waitForLock = true;
        }

        if (clawServo.getCurrentState() != DepoClawServo.ClawState.OPEN) {
            delay = 150;
            clawServo.open();
        }

        if (waitForLock) {
            hslideLock.open();
            delays.add(new Delay(delay, () -> {
                runToPosition(position1);
                delays.add(new Delay(500, hslideLock::downHslidesOut));
            }));
        } else {
            delays.add(new Delay(delay, () -> {
                runToPosition(position1);
            }));
        }
    }

    public void runToPosition(int position, DelayManager delays) {
        int position1 = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);

        if (hslideLock.getCurrentState() == LockState.DOWN) {
            delays.add(new Delay(100, () -> {
                hslideLock.open();
                runToPosition(position1);
                delays.add(new Delay(500, hslideLock::downHslidesOut));
            }));
        } else {
            runToPosition(position1);
        }
    }

    public void hslideInit() {
        if (!limitSwitch.isTouch()) {
            retract(hslideLock::close);
        }
    }

    public void runToInches(double inches, DelayManager delays, DepoClawServo clawServo) {
        int ticks = (int) (inches * ITDConstants.TICKS_PER_INCH);
        runToPosition(ticks, delays, clawServo);
    }

    public LockState getCurrentState() {
        return hslideLock.getCurrentState();
    }
}
