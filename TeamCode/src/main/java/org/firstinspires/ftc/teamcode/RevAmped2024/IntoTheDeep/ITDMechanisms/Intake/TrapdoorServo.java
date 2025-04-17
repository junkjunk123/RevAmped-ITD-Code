package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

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
            return ITDConstants.INTAKE_TRAPDOOR_SAMPLE_UNLOCKED;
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

    public void passThrough() {
        unlockSample();
    }

    public void unlockSample() {
        setPosition(ITDConstants.INTAKE_TRAPDOOR_SAMPLE_UNLOCKED);
        currentState = TrapdoorState.SAMPLE_UNLOCKED;
    }

    public TrapdoorState getCurrentState() {
        return currentState;
    }

    public void dropSample() {
        passThrough();
        delays.add(new Delay(500, this::close));
    }

    public void dropSample(ITDColor colorSensor, HwMotor intake, Runnable action) {
        intake.setPower(1f);
        passThrough();
        delays.add(new Delay(() -> colorSensor.getColor() == DetectionColor.None, () -> {
            delays.add(new Delay(300, () -> {
                close();
                action.run();
            }));
        }));
    }

    public void spitSample(HwMotor intake) {
        unlockSample();
        intake.setPower(-0.5f);
        delays.add(new Delay(500, () -> {
            close();
            intake.stop();
        }));
    }

    public void spitSample(ITDColor colorSensor, HwMotor intake, Runnable action, boolean fullPower) {
        unlockSample();
        if (!fullPower) {
            intake.setPower(-0.5f);
        } else {
            intake.setPower(-1f);
        }
        delays.add(new Delay(() -> colorSensor.getColor() == DetectionColor.None, () -> {
            delays.add(new Delay(750, () -> {
                close();
                intake.stop();
                action.run();
            }));
        }).setMaxTimeToRun(600));
    }

    public void spitSample(ITDColor colorSensor, HwMotor intake, Runnable action) {
        spitSample(colorSensor, intake, action, false);
    }

    public void spitSample(HwMotor intake, Runnable action) {
        unlockSample();
        intake.setPower(-0.5f);
        delays.add(new Delay(500, () -> {
            close();
            intake.stop();
            action.run();
        }));
    }

    public void spitSample(HwMotor intake, Runnable action, float newPower) {
        unlockSample();
        intake.setPower(-0.7f);
        delays.add(new Delay(500, () -> {
            close();
            intake.setPower(newPower);
            action.run();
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
        if (currentState == TrapdoorState.SAMPLE_UNLOCKED || currentState == TrapdoorState.OPEN) {
            close();
        } else {
            open();
        }
    }

    @NonNull
    @Override
    public String toString() {
        return "Trapdoor";
    }
}
