package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.util.function.BooleanSupplier;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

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

    public void basketDeposition(BooleanSupplier useWrist) {
        gyro.stop();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        clawServo.close();
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET);
        VHServos.setCurrentState(VHSlides.MGNState.BASKET_DEPO);
        delays.add(new Delay(useWrist, () -> gyro.start(GyroHandler.GyroState.BASKET_MIDDLE)));
    }

    public void specimenDepositUpClip() {
        gyro.stop();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG);
        delays.add(new Delay(500, () -> gyro.start(GyroHandler.GyroState.RUNG_UP)));
    }

    public void specimenDepositDownClip(boolean useVHslides) {
        gyro.start(GyroHandler.GyroState.RUNG_DOWN);
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.AUTO_RUNG_ARM_FINAL);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_FINAL);
        if (useVHslides) {
            delays.add(new Delay(200, () -> VHServos.setCurrentState(VHSlides.MGNState.RUNG_DEPO)));
        }
    }

    public void specimenIntake() {
        gyro.stop();
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        delays.add(new Delay(250, () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
            clawServo.specimenIntake();
            gyro.start(GyroHandler.GyroState.SPECIMEN_INTAKE);
        }));
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
        VHServos.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
    }

    public void giveToHumanPlayer() {
        gyro.stop();
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.GIVE_TO_HUMAN_PLAYER);
        delays.add(new Delay(500, () -> {tiltServo.setCurrentState(DepoTiltServo.TiltState.GIVE_TO_HUMAN_PLAYER); gyro.start(GyroHandler.GyroState.SPECIMEN_INTAKE);}));
        VHServos.setCurrentState(VHSlides.MGNState.GIVE_TO_HUMAN_PLAYER);
    }

    public void resetDepoArm() {
        clawServo.close();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        VHServos.setCurrentState(VHSlides.MGNState.NEUTRAL);
        gyro.stop();
    }

    public void transfer() {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        VHServos.setCurrentState(VHSlides.MGNState.TRANSFER);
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
