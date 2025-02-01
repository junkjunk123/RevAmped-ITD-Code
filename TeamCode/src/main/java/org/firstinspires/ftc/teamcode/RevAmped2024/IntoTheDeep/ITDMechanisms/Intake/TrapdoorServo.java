package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwServo;

public class TrapdoorServo extends HwServo {
    public enum TrapdoorState {
        OPEN,
        CLOSE
    }

    private TrapdoorState currentState = TrapdoorState.CLOSE;

    public TrapdoorServo(HardwareMap hardwareMap, String id, float initialPosition) {
        super(hardwareMap, id, initialPosition);

        if (initialPosition == ITDConstants.INTAKE_TRAPDOOR_CLOSED) {
            currentState = TrapdoorState.CLOSE;
        } else if (initialPosition == ITDConstants.INTAKE_TRAPDOOR_OPEN) {
            currentState = TrapdoorState.OPEN;
        }
    }

    public void close() {
        setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        currentState = TrapdoorState.CLOSE;
    }

    public void open() {
        setPosition(ITDConstants.INTAKE_TRAPDOOR_OPEN);
        currentState = TrapdoorState.OPEN;
    }

    public TrapdoorState getCurrentState() {
        return currentState;
    }

    public void dropSample(DelayManager delays) {
        open();
        delays.add(new Delay(500, this::close));
    }

    public void dropSample(DelayManager delays, HwMotor intake) {
        float power = intake.getPower();
        intake.setPower(-0.3f);
        open();

        delays.add(new Delay(500, () -> {
            close();
            intake.setPower(power);
        }));
    }

    public void setCurrentState(TrapdoorState state, float position) {
        this.currentState = state;
        setPosition(position);
    }

    public String trapdoorStateToString(TrapdoorState state) {
        return state.name();
    }

    public String trapdoorStateToString() {
        return trapdoorStateToString(currentState);
    }
}
