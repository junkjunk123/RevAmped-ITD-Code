package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDDualRevColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;

import java.util.function.BooleanSupplier;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwServo;

public class TrapdoorServo extends HwServo {
    public enum TrapdoorState {
        OPEN,
        CLOSE,
        SAMPLE_UNLOCKED
    }

    private TrapdoorState currentState = TrapdoorState.CLOSE;
    private final DelayManager delays;

    public TrapdoorServo(HardwareMap hardwareMap, String id, TrapdoorState trapdoorState, DelayManager delays) {
        super(hardwareMap, id);
        this.delays = delays;

        if (trapdoorState == TrapdoorState.OPEN) {
            open();
        } else {
            close();
        }

        setInitialPosition(trapdoorStateToPosition(trapdoorState));
    }

    public TrapdoorServo(HardwareMap hardwareMap, String id, TrapdoorState trapdoorState, float initialPosition, DelayManager delays) {
        super(hardwareMap, id, initialPosition);
        currentState = trapdoorState;
        this.delays = delays;
    }

    public TrapdoorServo(HardwareMap hardwareMap, String id, DelayManager delays) {
        super(hardwareMap, id);
        this.delays = delays;
    }

    public float trapdoorStateToPosition(TrapdoorState state) {
        if (state == TrapdoorState.OPEN) {
            return ITDConstants.INTAKE_TRAPDOOR_OPEN;
        } else if (state == TrapdoorState.CLOSE){
            return ITDConstants.INTAKE_TRAPDOOR_CLOSED;
        } else {
            return ITDConstants.INTAKE_TRAPDOOR_SPIT_TO_HUMAN_PLAYER;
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

    public void dropSample() {
        open();
        delays.add(new Delay(500, this::close));
    }

    public void dropSample(ITDColor colorSensor, HwMotor intake) {
        intake.stop();
        delays.add(new Delay(200, () -> intake.setPower(1f)));
        open();
        delays.add(new Delay(() -> colorSensor.getColor() == DetectionColor.None, this::close));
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
        this.currentState = state;
        setPosition(position);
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
}
