package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDDualRevColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.util.function.BooleanSupplier;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;

public class TrapdoorServo extends HwServo2 {
    public enum TrapdoorState implements ServoState {
        OPEN,
        CLOSE,
        SAMPLE_UNLOCKED;

        @Override
        public String getName() {
            return this.name();
        }
        @Override
        public float getPosition() {
            if (this == OPEN) {
                return ITDConstants.INTAKE_TRAPDOOR_OPEN;
            } else if (this == CLOSE) {
                return ITDConstants.INTAKE_TRAPDOOR_CLOSED;
            } else if (this == SAMPLE_UNLOCKED) {
                return ITDConstants.INTAKE_TRAPDOOR_SPIT_TO_HUMAN_PLAYER;
            } else {
                return -1f;
            }
        }
        }

    private TrapdoorState currentState = TrapdoorState.CLOSE;
    private final DelayManager delays;


    public TrapdoorServo(HardwareMap hardwareMap, String id, DelayManager delays) {
        super(hardwareMap, id, true);
        this.delays = delays;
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
        return (TrapdoorState)super.getCurrentState();
    }

    public void dropSample() {
        open();
        delays.add(new Delay(500, this::close));
    }

    public void dropSample(ITDDualRevColorSensor colorSensor) {
        open();
        delays.add(new Delay(() -> colorSensor.getColor() == ITDColorSensor.DetectionColor.None, () -> delays.add(new Delay(200, this::close))));
    }

    public void unlockSample() {
        setPosition(ITDConstants.INTAKE_TRAPDOOR_SPIT_TO_HUMAN_PLAYER);
        currentState = TrapdoorState.SAMPLE_UNLOCKED;
    }

    public void spitSample(HwMotor intake) {
        unlockSample();
        intake.setPower(-0.5f);
        delays.add(new Delay(500, () -> {
            open();
            intake.stop();
        }));
    }

    public void setCurrentState(TrapdoorState state, float position) {
        super.setCurrentState(state, position);
    }

    public String trapdoorStateToString(TrapdoorState state) {
        return state.name();
    }

    public String trapdoorStateToString() {
        return trapdoorStateToString(currentState);
    }

    public void toggleLock() {
        if (currentState == TrapdoorState.SAMPLE_UNLOCKED) {
            close();
        } else {
            unlockSample();
        }
    }

    @NonNull
    @Override
    public String toString() {
        return "Trapdoor";
    }

    @Override
    public TrapdoorState getInitialState() { return TrapdoorState.CLOSE; }
}