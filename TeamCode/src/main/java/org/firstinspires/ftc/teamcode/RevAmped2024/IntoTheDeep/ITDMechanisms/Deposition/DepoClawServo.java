package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.util.Arrays;
import java.util.HashMap;

import revAmped.components.Hardware.HwAnalogEncoder;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwSwitch;

public class DepoClawServo extends HwServo {
    public enum ClawState {
        OPEN,
        CLOSED,
        LOOSE_CLOSED,
        SUPER_LOOSE_CLOSED,
        SPECIMEN_INTAKE_OPEN
    }

    public enum ClawVoltageState {
        FULL_CLOSED,
        GRABBED_TRANSFER,
        OPENED;

        public boolean reached(double voltage) {
            if (this == GRABBED_TRANSFER) {
                return voltage > ITDConstants.VOLTAGE_CLAW_TRANSFER_CLOSED;
            } else if (this == FULL_CLOSED) {
                return voltage > ITDConstants.VOLTAGE_CLAW_FULL_CLOSED;
            } else if (this == OPENED) {
                return voltage > ITDConstants.VOLTAGE_CLAW_OPENED;
            } else {
                return true;
            }
        }

        public ClawState[] getState() {
            if (this == GRABBED_TRANSFER) {
                return new ClawState[] {ClawState.LOOSE_CLOSED, ClawState.CLOSED, ClawState.SUPER_LOOSE_CLOSED};
            } else if (this == FULL_CLOSED) {
                return new ClawState[] {ClawState.CLOSED};
            } else if (this == OPENED) {
                return new ClawState[] {ClawState.OPEN, ClawState.SPECIMEN_INTAKE_OPEN};
            } else {
                return null;
            }
        }
    }

    public HashMap<ClawVoltageState, Boolean> reachedMap = new HashMap<>();

    private ClawState currentState = ClawState.OPEN;
    private final HwAnalogEncoder clawVoltage;

    /**
     * initialize servos
     *
     * @param hardwareMap     HardwareMap to get servos from
     * @param id              name of servo
     * @param initialPosition starting servo position
     * @throws IllegalArgumentException exception
     */
    public DepoClawServo(HardwareMap hardwareMap, String id, ClawState clawState, float initialPosition, HwAnalogEncoder clawVoltage) throws IllegalArgumentException {
        super(hardwareMap, id, initialPosition);
        currentState = clawState;
        this.clawVoltage = clawVoltage;
        initReachedMap();
    }

    public DepoClawServo(HardwareMap hardwareMap, String id, ClawState clawState, HwAnalogEncoder clawVoltage) throws IllegalArgumentException {
        super(hardwareMap, id);
        this.clawVoltage = clawVoltage;
        setCurrentState(clawState);
        setInitialPosition(clawStateToPosition(clawState));
        initReachedMap();
    }

    public DepoClawServo(HardwareMap hardwareMap, String id, HwAnalogEncoder clawVoltage) throws IllegalArgumentException {
        super(hardwareMap, id);
        this.clawVoltage = clawVoltage;
        initReachedMap();
    }

    public float clawStateToPosition(ClawState currentState) {
        if (currentState == ClawState.OPEN) {
            return ITDConstants.DEPO_CLAW_OPEN;
        } else if (currentState == ClawState.CLOSED) {
            return ITDConstants.DEPO_CLAW_CLOSED;
        } else if (currentState == ClawState.LOOSE_CLOSED) {
            return ITDConstants.DEPO_CLAW_LOOSE_CLOSED;
        } else if (currentState == ClawState.SPECIMEN_INTAKE_OPEN) {
            return ITDConstants.SPEC_OPEN;
        } else if (currentState == ClawState.SUPER_LOOSE_CLOSED) {
            return ITDConstants.DEPO_CLAW_SUPER_LOOSE;
        } else {
            return -1f;
        }
    }

    public void open() {
        setCurrentState(ClawState.OPEN);
    }

    public void close() {
        setCurrentState(ClawState.CLOSED);
    }

    public void looseClose() {
        setCurrentState(ClawState.LOOSE_CLOSED);
    }

    public void specimenIntake() {
        setCurrentState(ClawState.SPECIMEN_INTAKE_OPEN);
    }

    public void superLooseClose() {
        setCurrentState(ClawState.SUPER_LOOSE_CLOSED);
    }

    public void setCurrentState(ClawState currentState) {
        this.currentState = currentState;
        float set = clawStateToPosition(currentState);

        if (set != -1f) {
            setPosition(set);
        }

        if (currentState != this.currentState) {
            reachedMap.forEach((voltageState, reached) -> {
                if (!Arrays.asList(voltageState.getState()).contains(currentState)) {
                    reachedMap.replace(voltageState, false);
                }
            });
        }
    }

    public void setCurrentState(ClawState currentState, float position) {
        this.currentState = currentState;
        setPosition(position);

        if (currentState != this.currentState) {
            reachedMap.forEach((voltageState, reached) -> {
                if (!Arrays.asList(voltageState.getState()).contains(currentState)) {
                    reachedMap.replace(voltageState, false);
                }
            });
        }
    }

    public ClawState getCurrentState() {
        return currentState;
    }

    public static String clawStateToString(ClawState state) {
        return state.name();
    }

    public String clawStateToString() {
        return clawStateToString(currentState);
    }

    public boolean isOpen() {
        return currentState != ClawState.LOOSE_CLOSED && currentState != ClawState.CLOSED && currentState != ClawState.SUPER_LOOSE_CLOSED;
    }

    public boolean hasSample() {
        return reachedMap.get(ClawVoltageState.FULL_CLOSED) || reached(ClawVoltageState.GRABBED_TRANSFER);
    }

    public boolean reached(ClawVoltageState servoVoltageState) {
        if (!Arrays.asList(servoVoltageState.getState()).contains(currentState)) {
            reachedMap.replace(servoVoltageState, false);
            return false;
        }

        if (reachedMap.get(servoVoltageState)) {
            return true;
        }

        if (servoVoltageState.reached(getVoltage())) {
            if (servoVoltageState == ClawVoltageState.FULL_CLOSED) {
                reachedMap.replace(ClawVoltageState.GRABBED_TRANSFER, true);
                reachedMap.replace(ClawVoltageState.OPENED, false);
            } else if (servoVoltageState == ClawVoltageState.GRABBED_TRANSFER) {
                reachedMap.replace(ClawVoltageState.OPENED, false);
            } else if (servoVoltageState == ClawVoltageState.OPENED) {
                reachedMap.replace(ClawVoltageState.GRABBED_TRANSFER, false);
                reachedMap.replace(ClawVoltageState.FULL_CLOSED, false);
            }

            reachedMap.replace(servoVoltageState, true);
            return true;
        }

        return false;
    }

    @Override
    public void update() {
        clawVoltage.update();
        super.update();
    }

    public double getVoltage() {
        return clawVoltage.getVoltage();
    }

    private void initReachedMap() {
        reachedMap.put(ClawVoltageState.FULL_CLOSED, false);
        reachedMap.put(ClawVoltageState.OPENED, false);
        reachedMap.put(ClawVoltageState.GRABBED_TRANSFER, false);
    }

    @NonNull
    @Override
    public String toString() {
        return "depoClaw";
    }
}
