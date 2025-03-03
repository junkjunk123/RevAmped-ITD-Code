package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.util.function.BooleanSupplier;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.Hardware.HwSwitch;

public class DepositionArm {
    private final DepoClawServo clawServo;
    private final DepoTiltServo tiltServo;
    private final DepoArmServo armServo;
    private final DepoWristServo wristServo;
    private final VHSlides VHServos;
    private final DepoTurretServo turretServo;
    private final DelayManager delays;
    private final GyroHandler gyro;

    public DepositionArm(GyroHandler gyro, DepoClawServo clawServo, DepoTiltServo tiltServo, DepoArmServo armServo, DepoWristServo wristServo, VHSlides vhServos, DepoTurretServo turretServo, DelayManager delays) {
        this.clawServo = clawServo;
        this.tiltServo = tiltServo;
        this.armServo = armServo;
        this.wristServo = wristServo;
        VHServos = vhServos;
        this.turretServo = turretServo;
        this.delays = delays;
        this.gyro = gyro;
    }

    public DepositionArm(RobotRevampedITD robot, DelayManager delays) {
        this(new GyroHandler(robot.pinpoint, robot.depoWrist, robot.depoTurret), robot.depoClaw, robot.depoTilt, robot.depoArm, robot.depoWrist, robot.VHSlide, robot.depoTurret, delays);
    }

    public DepositionArm(GyroHandler gyro, RobotRevampedITD robot, DelayManager delays) {
        this(gyro, robot.depoClaw, robot.depoTilt, robot.depoArm, robot.depoWrist, robot.VHSlide, robot.depoTurret, delays);
    }

    public void basketDeposition(BooleanSupplier startWrist) {
        gyro.stop();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        clawServo.close();
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET);
        VHServos.setCurrentState(VHSlides.MGNState.BASKET_DEPO);
        delays.add(new Delay(startWrist, () -> gyro.start(GyroHandler.GyroState.BASKET)));
    }

    public void basketDeposition() {
        gyro.stop();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        clawServo.close();
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET);
        VHServos.setCurrentState(VHSlides.MGNState.BASKET_DEPO);
        delays.add(new Delay(armServo::atBasketDepoForWrist, () -> gyro.start(GyroHandler.GyroState.BASKET)));
    }

    public void specimenDepositUpClip() {
        gyro.stop();
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL, ITDConstants.DEPO_TURRET_SAFE_POSITION);
        delays.add(new Delay((turretServo.getPosition() - ITDConstants.DEPO_TURRET_SAFE_POSITION)*255/15, () -> {
            wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
            armServo.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG);
            tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG);
        }));
    }

    public void specimenDepositDownClip(boolean useVHslides) {
        gyro.stop();
        wristServo.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL, ITDConstants.DEPO_TURRET_SAFE_POSITION);
        armServo.specDepoDownInitial();
        tiltServo.specDepoDownInitial();
        delays.add(new Delay((turretServo.getPosition() - ITDConstants.DEPO_TURRET_SAFE_POSITION)*255/15, () -> {
            if (useVHslides) {
                VHServos.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                delays.add(new Delay(VHServos::atSpecDepoForTurret, () -> gyro.start(GyroHandler.GyroState.RUNG_DOWN)));
            }
        }));
    }

    public void specimenIntake(boolean forceClawOpen) {
        gyro.stop();
        delays.addOptionalDelay(!forceClawOpen || (clawServo.getCurrentState() == DepoClawServo.ClawState.OPEN && clawServo.getCurrentState() == DepoClawServo.ClawState.SPECIMEN_INTAKE_OPEN), new Delay(250, () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
            turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
            armServo.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
            VHServos.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
            delays.add(new Delay(VHServos::atSpecIntakeForTurret, () -> {
                tiltServo.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
                clawServo.specimenIntake();
                gyro.start(GyroHandler.GyroState.SPECIMEN_INTAKE);
            }));
        }));
        clawServo.close();
    }

    public void specimenIntake(boolean forceClawOpen, BooleanSupplier startTurret) {
        gyro.stop();
        delays.addOptionalDelay(!forceClawOpen || (clawServo.getCurrentState() == DepoClawServo.ClawState.OPEN && clawServo.getCurrentState() == DepoClawServo.ClawState.SPECIMEN_INTAKE_OPEN), new Delay(250, () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
            turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
            armServo.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
            VHServos.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
            delays.add(new Delay(startTurret, () -> {
                tiltServo.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
                clawServo.specimenIntake();
                gyro.start(GyroHandler.GyroState.SPECIMEN_INTAKE);
            }));
        }));
        clawServo.close();
    }

    public void giveToHumanPlayer() {
        gyro.stop();
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.GIVE_TO_HUMAN_PLAYER);
        delays.add(new Delay(300, () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.GIVE_TO_HUMAN_PLAYER);
            gyro.start(GyroHandler.GyroState.SPECIMEN_INTAKE);
        }));
        VHServos.setCurrentState(VHSlides.MGNState.GIVE_TO_HUMAN_PLAYER);
    }

    public void resetDepoArm() {
        gyro.stop();
        VHServos.setCurrentState(VHSlides.MGNState.TRANSFER);
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        delays.addOptionalDelay(turretServo.getCurrentState() == DepoTurretServo.TurretState.NEUTRAL || turretServo.getCurrentState() == DepoTurretServo.TurretState.AUTO_BASKET, new Delay((turretServo.getPosition() - ITDConstants.DEPO_TURRET_SAFE_POSITION)*255/15, () -> {
            armServo.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
            VHServos.setCurrentState(VHSlides.MGNState.NEUTRAL);
        }));
        clawServo.close();
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
    }

    public void transfer() {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        VHServos.setCurrentState(VHSlides.MGNState.TRANSFER);
        clawServo.open();
        gyro.stop();
    }

    public void transfer(float MGNFinetune) {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        VHServos.MGNTransferFinetune(MGNFinetune);
        gyro.stop();
    }
}
