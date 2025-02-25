package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.Hardware.HwVoltageSensor;
import revAmped.components.MathUtil.SquIDController;
import revAmped.util.Range;

import java.util.concurrent.Callable;

public class hSlideMotor extends HwSlide {
    private final Callable<RobotRevampedITD.CycleState> cycleStateCallable;
    private final DepoClawServo claw;
    private final DelayManager delays;
    private boolean useSquID;
    private SquIDController controller;
    private hSlideLockServo slideLock;

    public enum HslideState {
        OUT,
        IN,
        RETRACTION
    }
    private HslideState currentState = HslideState.IN;

    public hSlideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch, Callable<RobotRevampedITD.CycleState> cycleStateCallable, DepoClawServo claw, DelayManager delays) {
        this(hardwareMap, id, direction, limitSwitch, cycleStateCallable, claw, delays, false);
    }


    public hSlideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch, Callable<RobotRevampedITD.CycleState> cycleStateCallable, DepoClawServo claw, DelayManager delays, boolean useSquID) {
        super(hardwareMap, id, direction, limitSwitch);
        this.claw = claw;
        this.delays = delays;
        setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.cycleStateCallable = cycleStateCallable;
        this.useSquID = useSquID;
        controller = new SquIDController(0.06f, 0.2f, 0, 8, 0, () -> currentState == HslideState.IN);
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void retract() {
        currentState = HslideState.RETRACTION;
        if (!useSquID) {
            retract(-1f, () -> currentState = HslideState.IN);
        } else {
            controller.runToPosition(-5, 5);
            delays.add(new Delay(limitSwitch::isTouch, () -> {controller.setHomed(); setPower(0f); currentState = HslideState.IN; if (slideLock != null) {slideLock.close();}}));
        }
    }

    public void retract(boolean skipSquID) {
        currentState = HslideState.RETRACTION;
        if (!useSquID || skipSquID) {
            retract(-1f, () -> currentState = HslideState.IN);
        } else {
            controller.runToPosition(-5, 5);
            delays.add(new Delay(limitSwitch::isTouch, () -> {controller.setHomed(); setPower(0f); currentState = HslideState.IN; if (slideLock != null) {slideLock.close();}}));
        }
    }

    public void retract(Runnable action) {
        currentState = HslideState.RETRACTION;
        if (!useSquID) {
            retract(-1, () -> {
                action.run();
                currentState = HslideState.IN;
            });
        } else {
            controller.runToPosition(-5, 5);
            delays.add(new Delay(limitSwitch::isTouch, () -> {controller.setHomed(); setPower(0f); currentState = HslideState.IN; action.run(); if (slideLock != null) {slideLock.close();}}));
        }
    }

    public void runToPosition(int position) {
        final int positionFinal = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);
        double delay = 0;

        if (positionFinal > 0) {
            currentState = HslideState.OUT;
        }

        try {
            if (currentState != HslideState.OUT) {
                delay = 75;

                if (slideLock != null) {
                    slideLock.open();
                }
            }

            if (claw.getCurrentState() != DepoClawServo.ClawState.OPEN && (cycleStateCallable.call() == RobotRevampedITD.CycleState.TRANSFER || cycleStateCallable.call() == RobotRevampedITD.CycleState.NEUTRAL)) {
                delay = 150;
                claw.open();
            }
        } catch (Exception e) {}

        if (!useSquID) {
            delays.add(new Delay(delay, () -> {super.runToPosition(positionFinal); if (slideLock != null) {
                delays.add(new Delay(150, () -> slideLock.setCurrentState(hSlideLockServo.LockState.DOWN_SLIDES_OUT)));
            }}));
        } else {
            delays.add(new Delay(delay, () -> {controller.runToPosition(positionFinal, 2); if (slideLock != null) {
                delays.add(new Delay(150, () -> slideLock.setCurrentState(hSlideLockServo.LockState.DOWN_SLIDES_OUT)));
            }}));
        }
    }

    public void hslideInit() {
        if (!limitSwitch.isTouch()) {
            if (useSquID) {
                useSquID = false;
                retract(() -> useSquID = true);
            } else {
                retract();
            }
        }
    }

    public void runToInches(double inches) {
        int ticks = (int) (inches * ITDConstants.TICKS_PER_INCH);
        runToPosition(ticks);
    }

    public HslideState getCurrentState() {
        return currentState;
    }

    public void stop() {
        super.stop();
        resetPosition();
    }

    public boolean isUseSquID() {
        return useSquID;
    }

    public void setUseSquID(boolean useSquID) {
        this.useSquID = useSquID;
    }

    @Override
    public void update() {
        super.update();

        if (useSquID) {
            if (getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }

            setPower(controller.run(getCurrentPosition()));
        }
    }
}
