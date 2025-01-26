package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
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
    private final DepoClawServo claw;
    private final vSlideMotor vslides;

    public enum HslideState {
        OUT,
        IN,
        RETRACTION
    }
    private HslideState currentState = HslideState.IN;

    public hSlideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch, DepoClawServo claw, vSlideMotor vslides) {
        super(hardwareMap, id, direction, limitSwitch);
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.claw = claw;
        this.vslides = vslides;
    }

    public void retract() {
        currentState = HslideState.RETRACTION;
        retract(() -> {
            if (getCurrentPosition() < 25) {
                return -0.8f;
            } else {
                return -1f;
            }
        }, () -> currentState = HslideState.IN);
    }

    public void retract(Runnable action) {
        currentState = HslideState.IN;
        retract(-1, () -> {action.run(); currentState = HslideState.IN;});
    }

    public void runToPosition(int position, DelayManager delays) {
        double delay = 0;

        if (claw.getCurrentState() != DepoClawServo.ClawState.OPEN && vslides.getCurrentState() == vSlideMotor.VSlideState.IN) {
            delay = 150;
            claw.open();
        }

        delays.add(new Delay(delay, () -> runToPosition(position)));
    }

    public void runToPosition(int position) {
        currentState = HslideState.OUT;
        int position1 = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);
        super.runToPosition(position1);
    }

    public void hslideInit() {
        if (!limitSwitch.isTouch()) {
            retract();
        }
    }

    public void runToInches(double inches, DelayManager delays) {
        int ticks = (int) (inches * ITDConstants.TICKS_PER_INCH);
        runToPosition(ticks, delays);
    }

    public HslideState getCurrentState() {
        return currentState;
    }
}
