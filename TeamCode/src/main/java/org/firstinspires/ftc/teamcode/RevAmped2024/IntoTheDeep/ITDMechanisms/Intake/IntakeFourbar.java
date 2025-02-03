package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

public class IntakeFourbar {
    private final IntakeFourbarArmServo fourbarArm;
    private final IntakeFourbarTiltServo fourbarTilt;
    private final DelayManager delays;

    public enum FourbarState {
        INTAKE,
        TRANSFER,
        EDGE_SAMPLES
    }
    private FourbarState currentState = FourbarState.TRANSFER;

    public IntakeFourbar(IntakeFourbarArmServo fourbarArm, IntakeFourbarTiltServo fourbarTilt, DelayManager delays) {
        this.fourbarArm = fourbarArm;
        this.fourbarTilt = fourbarTilt;
        this.delays = delays;
    }

    public IntakeFourbar(RobotRevampedITD robot, DelayManager delays) {
        this(robot.intakeArm, robot.intakeTilt, delays);
    }

    private IntakeFourbarArmServo.IntakeArmState fourbarStateToArmState(FourbarState fourbarState) {
        if (fourbarState == FourbarState.INTAKE) {
            return IntakeFourbarArmServo.IntakeArmState.INTAKE;
        } else if (fourbarState == FourbarState.TRANSFER) {
            return IntakeFourbarArmServo.IntakeArmState.TRANSFER;
        } else if (fourbarState == FourbarState.EDGE_SAMPLES) {
            return IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES;
        } else {
            return null;
        }
    }

    public FourbarState getCurrentState() {
        return currentState;
    }

    public IntakeFourbarArmServo.IntakeArmState fourbarStateToArmState() {
        return fourbarStateToArmState(getCurrentState());
    }

    public IntakeFourbarTiltServo.IntakeTiltState fourbarStateToTiltState(FourbarState fourbarState) {
        if (fourbarState == FourbarState.INTAKE) {
            return IntakeFourbarTiltServo.IntakeTiltState.INTAKE;
        } else if (fourbarState == FourbarState.TRANSFER) {
            return IntakeFourbarTiltServo.IntakeTiltState.TRANSFER;
        } else if (fourbarState == FourbarState.EDGE_SAMPLES) {
            return IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES;
        } else {
            return null;
        }
    }

    public IntakeFourbarTiltServo.IntakeTiltState fourbarStateToTiltState() {
        return fourbarStateToTiltState(getCurrentState());
    }

    private void intake() {
        currentState = FourbarState.INTAKE;
        fourbarArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.INTAKE);
        delays.add(new Delay(250, () -> fourbarTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.INTAKE)));
    }

    public void intake(boolean delay) {
        currentState = FourbarState.INTAKE;
        fourbarArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.INTAKE);

        if (delay) {
            delays.add(new Delay(250, () -> fourbarTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.INTAKE)));
        } else {
            fourbarTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.INTAKE);
        }
    }

    private void transfer() {
        currentState = FourbarState.TRANSFER;
        fourbarArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
        fourbarTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
    }

    private void edgeSamples() {
        currentState = FourbarState.EDGE_SAMPLES;
        fourbarArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES);
        fourbarTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES);
    }

    public void setCurrentState(FourbarState fourbarState) {
        if (fourbarState == FourbarState.INTAKE) {
            intake();
        } else if (fourbarState == FourbarState.TRANSFER) {
            transfer();
        } else if (fourbarState == FourbarState.EDGE_SAMPLES) {
            edgeSamples();
        }
    }
}
