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
    private boolean useGyro = true;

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

    public DepositionArm(RobotRevampedITD robot, DelayManager delays, boolean useGyro) {
        this(robot, delays);
        this.useGyro = useGyro;
    }

    public DepositionArm(GyroHandler gyro, RobotRevampedITD robot, DelayManager delays) {
        this(gyro, robot.depoClaw, robot.depoTilt, robot.depoArm, robot.depoWrist, robot.VHSlide, robot.depoTurret, delays);
    }

    public void basketDeposition(BooleanSupplier startWrist) {
        stopGyro();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        clawServo.close();
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET);
        delays.add(new Delay(200, () -> VHServos.setCurrentState(VHSlides.MGNState.BASKET_DEPO)));
        delays.add(new Delay(startWrist, () -> startGyro(GyroHandler.GyroState.BASKET)));
    }

    public void basketDeposition() {
        stopGyro();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        clawServo.close();
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET);
        delays.add(new Delay(200, () -> VHServos.setCurrentState(VHSlides.MGNState.BASKET_DEPO)));
        delays.add(new Delay(armServo::atBasketDepoForWrist, () -> startGyro(GyroHandler.GyroState.BASKET)));
    }

    public void autoBasketDepo(float turretPos) {
        autoBasketDepo(turretPos, () -> {});
    }

    public void autoBasketDepo(float turretPos, Runnable action) {
        clawServo.close();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET_AUTO);
        tiltServo.sampleDepoAutoDownInitial();
        delays.add(new Delay(200, () -> VHServos.setCurrentState(VHSlides.MGNState.BASKET_DEPO, ITDConstants.VH_MGN_SPECIMEN_INTAKE)));
        delays.add(new Delay(armServo::atBasketDepoForTurret, () -> {turretServo.setCurrentState(DepoTurretServo.TurretState.AUTO_BASKET, turretPos); action.run();}));
    }

    public void startGyro(GyroHandler.GyroState state) {
        if (useGyro) {
            gyro.start(state);
        }
    }

    public void stopGyro() {
        if (useGyro) {
            gyro.stop();
        }
    }

    public void specimenDepositUpClip() {
        stopGyro();
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL, ITDConstants.DEPO_TURRET_SAFE_POSITION);
        delays.add(new Delay((turretServo.getPosition() - ITDConstants.DEPO_TURRET_SAFE_POSITION)*255/15, () -> {
            wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
            armServo.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG);
            tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG);
        }));
    }

    public void specimenDepositDownClip(boolean useVHslides) {
        stopGyro();
        wristServo.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL, ITDConstants.DEPO_TURRET_SAFE_POSITION);
        armServo.specDepoDownInitial();
        tiltServo.specDepoDownInitial();
        delays.add(new Delay((turretServo.getPosition() - ITDConstants.DEPO_TURRET_SAFE_POSITION)*255/15, () -> {
            if (useVHslides) {
                VHServos.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                delays.add(new Delay(VHServos::atSpecDepoForTurret, () -> startGyro(GyroHandler.GyroState.RUNG_DOWN)));
            }
        }));
    }

    public void specimenIntake(boolean forceClawOpen) {
        stopGyro();
        delays.addOptionalDelay(!forceClawOpen || (clawServo.getCurrentState() == DepoClawServo.ClawState.OPEN && clawServo.getCurrentState() == DepoClawServo.ClawState.SPECIMEN_INTAKE_OPEN), new Delay(250, () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
            turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
            armServo.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
            VHServos.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
            delays.add(new Delay(VHServos::atSpecIntakeForTurret, () -> {
                tiltServo.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
                clawServo.specimenIntake();
                startGyro(GyroHandler.GyroState.SPECIMEN_INTAKE);
            }));
        }));
        clawServo.close();
    }

    public void specimenIntake(boolean forceClawOpen, BooleanSupplier startTurret, Runnable action) {
        stopGyro();
        delays.addOptionalDelay(!forceClawOpen || (clawServo.getCurrentState() == DepoClawServo.ClawState.OPEN && clawServo.getCurrentState() == DepoClawServo.ClawState.SPECIMEN_INTAKE_OPEN), new Delay(250, () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
            turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
            armServo.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
            VHServos.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
            delays.add(new Delay(startTurret, () -> {
                action.run();
                tiltServo.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
                clawServo.specimenIntake();
                startGyro(GyroHandler.GyroState.SPECIMEN_INTAKE);
            }));
        }));
        clawServo.close();
    }

    public void giveToHumanPlayer() {
        stopGyro();
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.GIVE_TO_HUMAN_PLAYER);
        delays.add(new Delay(300, () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.GIVE_TO_HUMAN_PLAYER);
            startGyro(GyroHandler.GyroState.SPECIMEN_INTAKE);
        }));
        VHServos.setCurrentState(VHSlides.MGNState.GIVE_TO_HUMAN_PLAYER);
    }

    public void resetDepoArm() {
        stopGyro();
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
        stopGyro();
    }

    public void transfer(float MGNFinetune) {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        VHServos.MGNTransferFinetune(MGNFinetune);
        stopGyro();
    }
}
