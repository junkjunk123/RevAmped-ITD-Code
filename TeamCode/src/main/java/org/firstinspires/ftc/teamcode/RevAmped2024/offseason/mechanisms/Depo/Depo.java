package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Depo;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.Intake;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeTurretServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeWristServo;

import java.util.function.BiConsumer;

import revAmped.components.CommandScheduler.Scheduler;

public class Depo {
    private final Scheduler scheduler;

    public Depo(Scheduler scheduler, HardwareMap hardwareMap) {
        this.scheduler = scheduler;
        DepoArmServo armServo = new DepoArmServo(hardwareMap, "depoArm", true);
        DepoTiltServo tiltServo = new DepoTiltServo(hardwareMap, "depoTilt", true);
        DepoClawServo clawServo = new DepoClawServo(hardwareMap, "depoClaw",true);
        DepoMGNServo mgnServo = new DepoMGNServo(hardwareMap, "depoMGN",true);
        servos = new Servos(armServo, tiltServo, mgnServo, clawServo);
        currentState = DepoState.TRANSFER;
    }

    public record Servos(DepoArmServo arm, DepoTiltServo tilt, DepoMGNServo mgn, DepoClawServo claw) {
        public void update() {
            arm.update();
            tilt.update();
            mgn.update();
            claw.update();
        }
    }
    public final Servos servos;

    public enum DepoState {
        TRANSFER((servos, scheduler) -> {
            servos.arm().setCurrentState(DepoArmServo.ArmState.TRANSFER);
            servos.tilt().setCurrentState(DepoTiltServo.TiltState.TRANSFER);
            servos.claw().setCurrentState(DepoClawServo.ClawState.OPEN);
            servos.mgn().setCurrentState(DepoMGNServo.MGNState.TRANSFER);
        }),
        BASKET_DEPO((servos, scheduler) -> {
            servos.arm().setCurrentState(DepoArmServo.ArmState.BASKET_DEPO);
            servos.tilt().setCurrentState(DepoTiltServo.TiltState.BASKET_DEPO);
            servos.mgn().setCurrentState(DepoMGNServo.MGNState.BASKET_DEPO);
            servos.claw().setCurrentState(DepoClawServo.ClawState.CLOSED);
        }),
        SPEC_INTAKE((servos, scheduler) -> {
            servos.arm().setCurrentState(DepoArmServo.ArmState.SPEC_INTAKE);
            servos.tilt().setCurrentState(DepoTiltServo.TiltState.SPEC_INTAKE);
            servos.mgn().setCurrentState(DepoMGNServo.MGNState.SPEC_INTAKE);
            servos.claw().setCurrentState(DepoClawServo.ClawState.OPEN);
        }),
        SPEC_DEPO((servos, scheduler) -> {
            servos.arm().setCurrentState(DepoArmServo.ArmState.SPEC_DEPO);
            servos.tilt().setCurrentState(DepoTiltServo.TiltState.SPEC_DEPO);
            servos.mgn().setCurrentState(DepoMGNServo.MGNState.SPEC_DEPO);
            servos.claw().setCurrentState(DepoClawServo.ClawState.CLOSED);
        });

        private BiConsumer<Servos, Scheduler> initialize;

        DepoState(BiConsumer<Servos, Scheduler> initialize) {
            this.initialize = initialize;
        }

        public void initialize(Servos servos, Scheduler scheduler) {
            initialize.accept(servos, scheduler);
        }
    }

    private DepoState currentState;

    public void update() {
        servos.update();
    }

    public void setCurrentState(DepoState currentState) {
        this.currentState = currentState;
        currentState.initialize(servos, scheduler);
    }

    public void setCurrentState(DepoState currentState, boolean init) {
        this.currentState = currentState;
        if (init) currentState.initialize(servos, scheduler);
    }

    public DepoState getCurrentState() {
        return currentState;
    }
}
