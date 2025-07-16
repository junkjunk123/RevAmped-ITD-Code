package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Constants;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Robot;

import java.util.function.BiConsumer;
import java.util.function.Function;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;

public class Intake {
    private final Scheduler scheduler;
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
    public ITDColorSensor colorSensor;
    private Robot.AllianceColor allianceColor;

    public enum IntakeState {
        INTAKE((servos, scheduler) -> {
            servos.arm().setCurrentState(IntakeArmServo.ArmState.INTAKE);
            servos.tilt().setCurrentState(IntakeTiltServo.TiltState.INTAKE);
            servos.wrist().setCurrentState(IntakeWristServo.WristState.INTAKE);
            servos.turret().setCurrentState(IntakeTurretServo.TurretState.INTAKE);
            servos.claw().setCurrentState(IntakeClawServo.ClawState.OPEN);
            finishedIntaking = false;
        }),

        TRANSFER((servos, scheduler) -> {
            servos.arm().setCurrentState(IntakeArmServo.ArmState.TRANSFER);
            servos.tilt().setCurrentState(IntakeTiltServo.TiltState.TRANSFER);
            servos.wrist().setCurrentState(IntakeWristServo.WristState.TRANSFER);
            servos.turret().setCurrentState(IntakeTurretServo.TurretState.TRANSFER);
            servos.claw().setCurrentState(IntakeClawServo.ClawState.CLOSE);
            finishedIntaking = true;
        }),

        DROP_TO_HUMAN_PLAYER((servos, scheduler) -> {
            servos.arm().setCurrentState(IntakeArmServo.ArmState.DROP_TO_HUMAN_PLAYER);
            servos.tilt().setCurrentState(IntakeTiltServo.TiltState.DROP_TO_HUMAN_PLAYER);
            servos.wrist().setCurrentState(IntakeWristServo.WristState.DROP_TO_HUMAN_PLAYER);
            servos.turret().setCurrentState(IntakeTurretServo.TurretState.DROP_TO_HUMAN_PLAYER);
            servos.claw().setCurrentState(IntakeClawServo.ClawState.CLOSE);
            finishedIntaking = true;
        }),

        NEUTRAL_HIGHER((servos, scheduler) -> {
            servos.arm().setCurrentState(IntakeArmServo.ArmState.NEUTRAL_HIGHER);
            servos.tilt().setCurrentState(IntakeTiltServo.TiltState.NEUTRAL);
            servos.wrist().setCurrentState(IntakeWristServo.WristState.TRANSFER);
            servos.turret().setCurrentState(IntakeTurretServo.TurretState.TRANSFER);
            servos.claw().setCurrentState(IntakeClawServo.ClawState.OPEN);
        }),

        NEUTRAL_LOWER((servos, scheduler) -> {
            servos.arm().setCurrentState(IntakeArmServo.ArmState.NEUTRAL_LOWER);
            servos.tilt().setCurrentState(IntakeTiltServo.TiltState.NEUTRAL);
            servos.wrist().setCurrentState(IntakeWristServo.WristState.TRANSFER);
            servos.turret().setCurrentState(IntakeTurretServo.TurretState.TRANSFER);
            servos.claw().setCurrentState(IntakeClawServo.ClawState.OPEN);
        });

        private BiConsumer<Servos, Scheduler> initialize;

        IntakeState(BiConsumer<Servos, Scheduler> initialize) {
            this.initialize = initialize;
        }

        public void initialize(Servos servos, Scheduler scheduler) {
            initialize.accept(servos, scheduler);
        }
    }

    private static boolean finishedIntaking;
    private IntakeState currentState;

    public Intake(Scheduler scheduler, HardwareMap hardwareMap, String armID, String tiltID, String wristID, String turretID, String clawID, String colorID) {
        finishedIntaking = true;
        this.scheduler = scheduler;
        IntakeArmServo intakeArm = new IntakeArmServo(hardwareMap, armID, true);
        IntakeTiltServo intakeTilt = new IntakeTiltServo(hardwareMap, tiltID, true);
        IntakeWristServo intakeWrist = new IntakeWristServo(hardwareMap, wristID, true);
        IntakeTurretServo intakeTurret = new IntakeTurretServo(hardwareMap, turretID, true);
        IntakeClawServo intakeClaw = new IntakeClawServo(hardwareMap, clawID, true);
        servos = new Servos(intakeArm, intakeTilt, intakeWrist, intakeTurret, intakeClaw);
        colorSensor = new ITDColorSensor(hardwareMap, colorID);
        currentState = IntakeState.INTAKE;
    }

    public void setCurrentState(IntakeState currentState) {
        this.currentState = currentState;
        currentState.initialize(servos, scheduler);
    }

    public boolean finishedIntaking() {
        return finishedIntaking;
    }

    public IntakeState getCurrentState() {
        return currentState;
    }

    public void clawGrab(boolean allowYellows) {
        ITDColor.DetectionColor color = colorSensor.getColor(Constants.COLOR_SENSOR_MAX_DISTANCE);

        if (correctColorSpec(color) || (allowYellows && color == ITDColor.DetectionColor.Yellow)) {
            servos.claw.close();
            scheduler.add(new Delay(200, () -> setCurrentState(IntakeState.TRANSFER)));
        }
    }

    public void clawGrab(Function<ITDColor.DetectionColor, Boolean> allowColor) {
        if (allowColor.apply(colorSensor.getColor(Constants.COLOR_SENSOR_MAX_DISTANCE))) {
            servos.claw.close();
            scheduler.add(new Delay(200, () -> setCurrentState(IntakeState.TRANSFER)));
        }
    }

    public void clawGrabWithoutColorSensor() {
        servos.claw.close();
        scheduler.add(new Delay(200, () -> setCurrentState(IntakeState.TRANSFER)));
    }

    public void update() {
        colorSensor.update();
        servos.update();
        switch (currentState) {
            case INTAKE -> {}
        }
    }

    public void setAllianceColor(Robot.AllianceColor allianceColor) {
        this.allianceColor = allianceColor;
    }

    public Robot.AllianceColor getAllianceColor() {
        return allianceColor;
    }

    public boolean correctColor(ITDColor.DetectionColor color) {
        return color == ITDColor.DetectionColor.Yellow || correctColorSpec(color);
    }

    public boolean correctColorSpec(ITDColor.DetectionColor color) {
        return (color == ITDColor.DetectionColor.Red && allianceColor == Robot.AllianceColor.Red) || (color == ITDColor.DetectionColor.Blue || allianceColor == Robot.AllianceColor.Blue);
    }
}
