package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.pedropathing.util.CustomPIDFCoefficients;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;
import revAmped.util.Range;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideLockServo.LockState;

import java.util.concurrent.Callable;
import java.util.concurrent.locks.Lock;

public class hSlideMotor extends HwSlide {
    private final Callable<RobotRevampedITD.CycleState> cycleStateCallable;
    private final DepoClawServo claw;
    private final DelayManager delays;

    public enum HslideState {
        OUT,
        IN,
        RETRACTION
    }
    private HslideState currentState = HslideState.IN;

    public hSlideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch, Callable<RobotRevampedITD.CycleState> cycleStateCallable, DepoClawServo claw, DelayManager delays) {
        super(hardwareMap, id, direction, limitSwitch);
        this.claw = claw;
        this.delays = delays;
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.cycleStateCallable = cycleStateCallable;
    }

    public hSlideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch, Callable<RobotRevampedITD.CycleState> cycleStateCallable, DepoClawServo claw, DelayManager delays, CustomPIDFCoefficients PIDF) {
        super(hardwareMap, id, direction, limitSwitch, PIDF);
        this.claw = claw;
        this.delays = delays;
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.cycleStateCallable = cycleStateCallable;
    }

    public void retract() {
        currentState = HslideState.RETRACTION;
        retract(() -> {
            if (getCurrentPosition() < 25) {
                return -0.8f;
            } else {
                return -1f;
            }
        }, () -> {currentState = HslideState.IN;});
    }

    public void retract(Runnable action) {
        currentState = HslideState.IN;
        retract(-1, () -> {action.run(); currentState = HslideState.IN;});
    }

    public void runToPosition(int position) {
        double delay = 0;

        try {
            if (claw.getCurrentState() != DepoClawServo.ClawState.OPEN && cycleStateCallable.call() == RobotRevampedITD.CycleState.TRANSFER) {
                delay = 150;
                claw.open();
            }
        } catch (Exception e) {}

        delays.add(new Delay(delay, () -> super.runToPosition(position)));
    }

    public void runToPosition(int position, boolean useCustomPIDF) {
        if (!useCustomPIDF) {
            runToPosition(position);
        } else {
            super.runToPosition(position, true);
        }
    }

    public void hslideInit() {
        if (!limitSwitch.isTouch()) {
            retract();
        }
    }

    public void runToInches(double inches) {
        int ticks = (int) (inches * ITDConstants.TICKS_PER_INCH);
        runToPosition(ticks);
    }

    public HslideState getCurrentState() {
        return currentState;
    }
}
