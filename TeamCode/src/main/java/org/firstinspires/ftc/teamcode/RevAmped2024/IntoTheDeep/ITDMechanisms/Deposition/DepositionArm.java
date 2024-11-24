package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.util.function.BooleanSupplier;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;

public class DepositionArm {
    private final DepoClawServo clawServo;
    private final DepoTiltServo tiltServo;
    private final DepoArmServo armServo;
    private final DepoWristServo wristServo;
    private final VHSlides VHServos;
    private final DelayManager delays;

    public DepositionArm(DepoClawServo clawServo, DepoTiltServo tiltServo, DepoArmServo armServo, DepoWristServo wristServo, VHSlides vhServos, DelayManager delays) {
        this.clawServo = clawServo;
        this.tiltServo = tiltServo;
        this.armServo = armServo;
        this.wristServo = wristServo;
        VHServos = vhServos;
        this.delays = delays;
    }

    public void basketDeposition(BooleanSupplier useWrist) {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        clawServo.close();
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET);
        VHServos.setCurrentMGNState(VHSlides.MGNState.BASKET_DEPO);
        delays.add(new Delay(useWrist, () -> wristServo.setCurrentState(DepoWristServo.WristState.GYRO_BASKET)));
    }

    public void specimenDeposit() {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG);
        delays.add(new Delay(500, () -> wristServo.setCurrentState(DepoWristServo.WristState.GYRO_RUNG)));
    }

    public void specimenIntake() {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
        VHServos.setCurrentMGNState(VHSlides.MGNState.SPECIMEN_INTAKE);
    }

    public void resetDepoArm() {
        clawServo.close();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        VHServos.setCurrentMGNState(VHSlides.MGNState.NEUTRAL);
    }

    public void transfer() {
        armServo.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        VHServos.setCurrentMGNState(VHSlides.MGNState.TRANSFER);
    }

    public void transfer(float MGNFinetune) {
        armServo.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        VHServos.MGNTransferFinetune(MGNFinetune);
    }
}
