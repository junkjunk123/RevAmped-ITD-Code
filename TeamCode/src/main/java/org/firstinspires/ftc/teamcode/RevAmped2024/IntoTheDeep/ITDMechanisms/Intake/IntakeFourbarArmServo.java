package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwVoltageSensor;

public class IntakeFourbarArmServo extends HwServo {
    public enum IntakeArmState {
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES,
        MIDDLE
    }

    private IntakeArmState currentState = IntakeArmState.TRANSFER;
    private final HwVoltageSensor intakeArmVoltageSensor;
    private boolean reached = true;

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id, IntakeArmState state, HwVoltageSensor intakeArmVoltageSensor) throws IllegalArgumentException {
        super(hardwareMap, id);
        this.intakeArmVoltageSensor = intakeArmVoltageSensor;
        setCurrentState(state);
        setInitialPosition(fourbarBarStateToPosition(state));
    }

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id, HwVoltageSensor intakeArmVoltageSensor) throws IllegalArgumentException {
        super(hardwareMap, id);
        this.intakeArmVoltageSensor = intakeArmVoltageSensor;
    }

    public IntakeFourbarArmServo(HardwareMap hardwareMap, String id, IntakeArmState state, float position, HwVoltageSensor intakeArmVoltageSensor) throws IllegalArgumentException {
        super(hardwareMap, id, position);
        this.currentState = state;
        this.intakeArmVoltageSensor = intakeArmVoltageSensor;
    }

    public void setCurrentState(IntakeArmState state) {
        this.currentState = state;
        float set = fourbarBarStateToPosition(state);

        if (set != -1f) {
            setPosition(set);
        }
    }

    private float fourbarBarStateToPosition(IntakeArmState state) {
        if (state == IntakeArmState.TRANSFER) {
            return ITDConstants.INTAKE_ARM_UP;
        } else if (state == IntakeArmState.INTAKE) {
            return ITDConstants.INTAKE_ARM_COLLECT;
        } else if (state == IntakeArmState.EDGE_SAMPLES) {
            return ITDConstants.INTAKE_ARM_EDGE_SAMPLES;
        } else if (state == IntakeArmState.MIDDLE) {
            return ITDConstants.INTAKE_ARM_MIDDLE;
        } else {
            return -1f;
        }
    }

    public void setCurrentState(IntakeArmState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);
    }

    public IntakeArmState getCurrentState() {
        return currentState;
    }

    public static String intakeTwobarStateToString(IntakeArmState state) {
        return state.name();
    }

    public String intakeTwobarStateToString() {
        return intakeTwobarStateToString(currentState);
    }

    public boolean reachedTransfer() {
        if (currentState != IntakeArmState.TRANSFER) {
            return false;
        } else if (reached) {
            return true;
        }

        reached = intakeArmVoltageSensor.getVoltage() > ITDConstants.VOLTAGE_INTAKEARM_TRANSFER;
        return reached;
    }

    @Override
    public void setPosition(float position) {
        if (getPosition() != position) {
            reached = false;
        }

        super.setPosition(position);
    }

    @Override
    public void update() {
        intakeArmVoltageSensor.update();
        super.update();
    }
}
