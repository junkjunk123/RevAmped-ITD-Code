package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import java.util.function.BooleanSupplier;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

public class DepositionArm {
    private final DepoClawServo clawServo;
    private final DepoTiltServo tiltServo;
    private final DepoArmServo armServo;
    private final DepoWristServo wristServo;
    private final VHSlides VHServos;
    private final DelayManager delays;
    private final GyroHandler gyro;

    public DepositionArm(GyroHandler gyro, DepoClawServo clawServo, DepoTiltServo tiltServo, DepoArmServo armServo, DepoWristServo wristServo, VHSlides vhServos, DelayManager delays) {
        this.clawServo = clawServo;
        this.tiltServo = tiltServo;
        this.armServo = armServo;
        this.wristServo = wristServo;
        VHServos = vhServos;
        this.delays = delays;
        this.gyro = gyro;
    }

    public void basketDeposition(BooleanSupplier useWrist) {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        clawServo.close();
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET);
        VHServos.setCurrentState(VHSlides.MGNState.BASKET_DEPO);
        delays.add(new Delay(useWrist, () -> gyro.start(GyroHandler.GyroState.BASKET_MIDDLE)));
    }

    public void specimenDeposit() {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG);
        delays.add(new Delay(500, () -> gyro.start(GyroHandler.GyroState.RUNG)));
    }

    public void specimenIntake() {
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        delays.add(new Delay(250, () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
            clawServo.specimenIntake();
            gyro.start(GyroHandler.GyroState.SPECIMEN_INTAKE);
        }));
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
        VHServos.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
    }

    public void giveToHumanPlayer() {
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.GIVE_TO_HUMAN_PLAYER);
        delays.add(new Delay(500, () -> tiltServo.setCurrentState(DepoTiltServo.TiltState.GIVE_TO_HUMAN_PLAYER)));
        VHServos.setCurrentState(VHSlides.MGNState.GIVE_TO_HUMAN_PLAYER);
    }

    public void resetDepoArm() {
        clawServo.close();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        VHServos.setCurrentState(VHSlides.MGNState.NEUTRAL);
        gyro.stop();
    }

    public void transfer() {
        armServo.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        VHServos.setCurrentState(VHSlides.MGNState.TRANSFER);
        gyro.stop();
    }

    public void transfer(float MGNFinetune) {
        armServo.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        VHServos.MGNTransferFinetune(MGNFinetune);
    }

    public DepoArmServo getArmServo() {
        return armServo;
    }
}
