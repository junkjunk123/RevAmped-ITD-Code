
package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;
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
        PASS_THROUGH;

        @Override
        public float getPosition() {
            if (this == OPEN) {
                return ITDConstants.INTAKE_TRAPDOOR_OPEN;
            } else if (this == CLOSE) {
                return ITDConstants.INTAKE_TRAPDOOR_CLOSED;
            } else if (this == PASS_THROUGH) {
                return ITDConstants.INTAKE_TRAPDOOR_PASS_THROUGH;
            } else {
                return -1f;
            }
        }
    }

    private final DelayManager delays;


    public TrapdoorServo(HardwareMap hardwareMap, String id, boolean setPosition, TrapdoorState initialState, DelayManager delays) {
        super(hardwareMap, id, setPosition, initialState);
        this.delays = delays;
    }


    public void close() {
        setCurrentState(TrapdoorState.CLOSE);
    }

    public void open() {
        setCurrentState(TrapdoorState.OPEN);
    }

    //public void passThrough() {
        //setCurrentState(TrapdoorState.PASS_THROUGH);
    //}

    public TrapdoorState getCurrentState() {
        return (TrapdoorState) super.getCurrentState();
    }

    public void dropSample() {
        //passThrough();
        delays.add(new Delay(500, this::close));
    }

    public void dropSample(ITDColor colorSensor, HwMotor intake, Runnable action) {
        intake.stop();
        delays.add(new Delay(100, () -> intake.setPower(1f)));
        //passThrough();
        delays.add(new Delay(() -> colorSensor.getColor() == DetectionColor.None, () -> {close(); action.run();}));
    }

    public void spitSample(HwMotor intake) {
        open();
        intake.setPower(-0.5f);
        delays.add(new Delay(500, () -> {
            close();
            intake.stop();
        }));
    }

    public void setCurrentState(TrapdoorState state, float position) {
        super.setCurrentState(state, position);
    }

    public void toggleLock() {
        if (currentState == TrapdoorState.OPEN || currentState == TrapdoorState.PASS_THROUGH) {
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

    @Override
    public TrapdoorState getInitialState() {
        return (TrapdoorState) super.getInitialState();
    }
}
