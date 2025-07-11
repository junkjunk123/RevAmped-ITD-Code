package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.Consumer;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;

public class Intake {
    private Scheduler scheduler;
    public record Servos(IntakeArmServo arm, IntakeTiltServo tilt, IntakeWristServo wrist, IntakeTurretServo turret, IntakeClawServo claw) {
        public void update() {
            arm.update();
            tilt.update();
            wrist.update();
            turret.update();
            claw.update();
        }
    }
    public Servos servos;

    public enum IntakeState {
        INTAKE(s -> {
            s.arm().setCurrentState(IntakeArmServo.ArmState.INTAKE);
            s.tilt().setCurrentState(IntakeTiltServo.TiltState.INTAKE);
            s.wrist().setCurrentState(IntakeWristServo.WristState.INTAKE);
            s.turret().setCurrentState(IntakeTurretServo.TurretState.INTAKE);
            s.claw().setCurrentState(IntakeClawServo.ClawState.OPEN);
        }),
        TRANSFER(s -> {
            s.arm().setCurrentState(IntakeArmServo.ArmState.TRANSFER);
            s.tilt().setCurrentState(IntakeTiltServo.TiltState.TRANSFER);
            s.wrist().setCurrentState(IntakeWristServo.WristState.TRANSFER);
            s.turret().setCurrentState(IntakeTurretServo.TurretState.TRANSFER);
            s.claw().setCurrentState(IntakeClawServo.ClawState.CLOSE);
        }),
        DROP_TO_HUMAN_PLAYER(s -> {
            s.arm().setCurrentState(IntakeArmServo.ArmState.DROP_TO_HUMAN_PLAYER);
            s.tilt().setCurrentState(IntakeTiltServo.TiltState.DROP_TO_HUMAN_PLAYER);
            s.wrist().setCurrentState(IntakeWristServo.WristState.DROP_TO_HUMAN_PLAYER);
            s.turret().setCurrentState(IntakeTurretServo.TurretState.DROP_TO_HUMAN_PLAYER);
            s.claw().setCurrentState(IntakeClawServo.ClawState.CLOSE);
        });

        Consumer<Servos> setServoStates;

        IntakeState(Consumer<Servos> setServoStates) {
            this.setServoStates = setServoStates;
        }

        public void run(Servos servos) {
            setServoStates.accept(servos);
        }
    }
    private boolean finishedIntaking = true;
    private IntakeState currentState;

    public Intake(Scheduler scheduler, HardwareMap hardwareMap, String armID, String tiltID, String wristID, String turretID, String clawID, String clawEncoderID) {
        this.scheduler = scheduler;
        IntakeArmServo intakeArm = new IntakeArmServo(hardwareMap, armID, true);
        IntakeTiltServo intakeTilt = new IntakeTiltServo(hardwareMap, tiltID, true);
        IntakeWristServo intakeWrist = new IntakeWristServo(hardwareMap, wristID, true);
        IntakeTurretServo intakeTurret = new IntakeTurretServo(hardwareMap, turretID, true);
        IntakeClawServo intakeClaw = new IntakeClawServo(hardwareMap, clawID, clawEncoderID, true);
        servos = new Servos(intakeArm, intakeTilt, intakeWrist, intakeTurret, intakeClaw);
    }

    public void setCurrentState(IntakeState currentState) {
        this.currentState = currentState;
        currentState.run(servos);

        if (currentState == IntakeState.INTAKE) finishedIntaking = false;
        else finishedIntaking = false;
    }

    public boolean finishedIntaking() {
        return finishedIntaking;
    }

    public IntakeState getCurrentState() {
        return currentState;
    }

    public void clawGrab() {
        servos.claw().setCurrentState(IntakeClawServo.ClawState.FULL_CLOSE);

        scheduler.add(new Delay(200, () -> {
            if (servos.claw().reached(IntakeClawServo.ClawVoltageState.CLOSED_NO_SAMPLE)) {
                servos.claw().setCurrentState(IntakeClawServo.ClawState.OPEN);
            } else {
                setCurrentState(IntakeState.TRANSFER);
            }
        }));
    }

    public void update() {
        servos.update();
        switch (currentState) {
            case INTAKE:
                break;
        }
    }
}
