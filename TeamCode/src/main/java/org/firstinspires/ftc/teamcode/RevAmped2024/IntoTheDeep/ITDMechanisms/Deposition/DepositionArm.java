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
    private final VHSlides MGNServo;
    private final DepoTurretServo turretServo;
    private final DelayManager delays;
    private final GyroHandler gyro;
    private boolean useGyro = true;

    public DepositionArm(GyroHandler gyro, DepoClawServo clawServo, DepoTiltServo tiltServo, DepoArmServo armServo, DepoWristServo wristServo, VHSlides vhServos, DepoTurretServo turretServo, DelayManager delays) {
        this.clawServo = clawServo;
        this.tiltServo = tiltServo;
        this.armServo = armServo;
        this.wristServo = wristServo;
        MGNServo = vhServos;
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
        delays.add(new Delay(200, () -> MGNServo.setCurrentState(VHSlides.MGNState.BASKET_DEPO)));
        delays.add(new Delay(startWrist, () -> startGyro(GyroHandler.GyroState.BASKET)));
    }

    public void basketDeposition() {
        stopGyro();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        clawServo.close();
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET);
        delays.add(new Delay(200, () -> MGNServo.setCurrentState(VHSlides.MGNState.BASKET_DEPO)));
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
        delays.add(new Delay(200, () -> MGNServo.setCurrentState(VHSlides.MGNState.BASKET_DEPO, ITDConstants.VH_MGN_SPECIMEN_INTAKE)));
        delays.add(new Delay(armServo::atBasketDepoForTurret, () -> {turretServo.setCurrentState(DepoTurretServo.TurretState.AUTO_BASKET, turretPos); action.run();}));
    }

    public void autoBasketDepoSub(float turretPos, Runnable action) {
        clawServo.close();
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET_AUTO);
        tiltServo.sampleDepoAutoDownInitial();
        delays.add(new Delay(200, () -> MGNServo.setCurrentState(VHSlides.MGNState.BASKET_DEPO, ITDConstants.VH_MGN_SPECIMEN_INTAKE)));
        delays.add(new Delay(armServo::atBasketDepoForTurret, () -> {turretServo.setCurrentState(DepoTurretServo.TurretState.AUTO_BASKET, turretPos); wristServo.setCurrentState(DepoWristServo.WristState.SPEC_INTAKE); action.run();}));
    }

    public void autoBasketDepo() {
        stopGyro();
        clawServo.close();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET_AUTO);
        tiltServo.sampleDepoAutoDownInitial();
        delays.add(new Delay(200, () -> MGNServo.setCurrentState(VHSlides.MGNState.BASKET_DEPO, ITDConstants.VH_MGN_SPECIMEN_INTAKE)));
        delays.add(new Delay(armServo::atBasketDepoForTurret, () -> startGyro(GyroHandler.GyroState.BASKET_TURRET)));
    }

    public void teleopInitialBasketDepo() {
        stopGyro();
        clawServo.close();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET_AUTO);
        tiltServo.sampleDepoAutoDownInitial();
        delays.add(new Delay(200, () -> MGNServo.setCurrentState(VHSlides.MGNState.BASKET_DEPO, ITDConstants.VH_MGN_HIGH_BASKET)));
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

    public void specimenDepositStraightClip() {
        stopGyro();
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL, ITDConstants.DEPO_TURRET_SAFE_POSITION);
        wristServo.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
        delays.add(new Delay((turretServo.getPosition() - ITDConstants.DEPO_TURRET_SAFE_POSITION)*255/15, () -> {
            armServo.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG);
            tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG);

            if (useGyro) {
                delays.add(new Delay(MGNServo::atSpecDepoForTurret, () -> startGyro(GyroHandler.GyroState.RUNG_DOWN)));
            }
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
                MGNServo.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                if (useGyro) {
                    delays.add(new Delay(MGNServo::atSpecDepoForTurret, () -> startGyro(GyroHandler.GyroState.RUNG_DOWN)));
                }
            }
        }));
    }

    public void specDepoStraightClip(boolean useVHslides) {
        stopGyro();
        wristServo.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL, ITDConstants.DEPO_TURRET_SAFE_POSITION);
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG);
        delays.add(new Delay((turretServo.getPosition() - ITDConstants.DEPO_TURRET_SAFE_POSITION)*255/15, () -> {
            if (useVHslides) {
                MGNServo.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                if (useGyro) {
                    delays.add(new Delay(MGNServo::atSpecDepoForTurret, () -> startGyro(GyroHandler.GyroState.RUNG_DOWN)));
                }
            }
        }));
    }

    public void specimenDepositStraightClipAutoTurret(BooleanSupplier turret) {
        stopGyro();
        wristServo.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL, ITDConstants.DEPO_TURRET_SAFE_POSITION);
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG);
        delays.add(new Delay((turretServo.getPosition() - ITDConstants.DEPO_TURRET_SAFE_POSITION)*255/15, () -> {
            MGNServo.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
            //delays.add(new Delay(() -> MGNServo.atSpecDepoForTurret() && turret.getAsBoolean(), () -> turretServo.setCurrentState(DepoTurretServo.TurretState.AUTO_RUNG)));
        }));
    }

    public void specimenDepositStraightClipAuto() {
        stopGyro();
        wristServo.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
        armServo.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG);
        MGNServo.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
    }

    public void specimenIntake(boolean forceClawOpen) {
        stopGyro();
        delays.add(new Delay(() -> clawServo.reached(DepoClawServo.ClawVoltageState.FULL_CLOSED) || !forceClawOpen, () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
            armServo.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
            MGNServo.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
            delays.add(new Delay(MGNServo::atSpecIntakeForTurret, () -> {
                wristServo.setCurrentState(DepoWristServo.WristState.SPEC_INTAKE);
                tiltServo.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
                clawServo.specimenIntake();
                startGyro(GyroHandler.GyroState.SPECIMEN_INTAKE);
            }));
        }));
        clawServo.close();
    }

    public void specimenIntakeAuto() {
        stopGyro();
        delays.add(new Delay(() -> clawServo.reached(DepoClawServo.ClawVoltageState.FULL_CLOSED), () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            wristServo.setCurrentState(DepoWristServo.WristState.SPEC_INTAKE);
            turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
            armServo.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
            MGNServo.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
            delays.add(new Delay(MGNServo::atSpecIntakeForTurret, () -> {
                tiltServo.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
                clawServo.specimenIntake();
                turretServo.setCurrentState(DepoTurretServo.TurretState.AUTO_SPECIMEN_INTAKE);
            }));
        }));
        clawServo.close();
    }

    public void specimenIntake(boolean forceClawOpen, BooleanSupplier startTurret, Runnable action) {
        stopGyro();
        delays.add(new Delay(() -> clawServo.reached(DepoClawServo.ClawVoltageState.FULL_CLOSED) || !forceClawOpen, () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            wristServo.setCurrentState(DepoWristServo.WristState.SPEC_INTAKE);
            turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
            armServo.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
            MGNServo.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
            delays.add(new Delay(startTurret, () -> {
                action.run();
                tiltServo.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
                clawServo.specimenIntake();
                startGyro(GyroHandler.GyroState.SPECIMEN_INTAKE);
            }));
        }));
    }

    public void specimenIntakeAuto(BooleanSupplier startTurret, Runnable action) {
        stopGyro();
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        wristServo.setCurrentState(DepoWristServo.WristState.SPEC_INTAKE);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.SPECIMEN_INTAKE);
        MGNServo.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
        delays.add(new Delay(startTurret, () -> {
            action.run();
            tiltServo.setCurrentState(DepoTiltServo.TiltState.SPECIMEN_INTAKE);
            clawServo.specimenIntake();
            turretServo.setCurrentState(DepoTurretServo.TurretState.AUTO_SPECIMEN_INTAKE);
        }));
        clawServo.close();
    }

    public void giveToHumanPlayer() {
        stopGyro();
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.GIVE_TO_HUMAN_PLAYER);
        delays.add(new Delay(600, () -> {
            tiltServo.setCurrentState(DepoTiltServo.TiltState.GIVE_TO_HUMAN_PLAYER);
            wristServo.setCurrentState(DepoWristServo.WristState.SPEC_INTAKE);
        }));
        MGNServo.setCurrentState(VHSlides.MGNState.GIVE_TO_HUMAN_PLAYER);
    }

    public void resetDepoArm() {
        stopGyro();
        MGNServo.setCurrentState(VHSlides.MGNState.TRANSFER);
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        delays.addOptionalDelay(turretServo.getCurrentState() == DepoTurretServo.TurretState.NEUTRAL || turretServo.getCurrentState() == DepoTurretServo.TurretState.AUTO_BASKET, new Delay((turretServo.getPosition() - ITDConstants.DEPO_TURRET_SAFE_POSITION)*255/5, () -> {
            armServo.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
            MGNServo.setCurrentState(VHSlides.MGNState.NEUTRAL);
        }));
        clawServo.close();
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
    }

    public void resetDepoArmAuto() {
        stopGyro();
        MGNServo.setCurrentState(VHSlides.MGNState.TRANSFER);
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        MGNServo.setCurrentState(VHSlides.MGNState.NEUTRAL);
        clawServo.close();
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
    }

    public void resetDepoArmBasketAuto() {
        stopGyro();
        MGNServo.setCurrentState(VHSlides.MGNState.TRANSFER);
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        armServo.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        MGNServo.setCurrentState(VHSlides.MGNState.NEUTRAL);
        delays.add(new Delay(armServo::belowBasketDepoForClaw, clawServo::close));
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
    }

    public void transfer() {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        MGNServo.setCurrentState(VHSlides.MGNState.TRANSFER, ITDConstants.VH_MGN_TRANSFER + 5/255f);
        clawServo.open();
        stopGyro();
    }

    public void transfer(boolean openClaw) {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        MGNServo.setCurrentState(VHSlides.MGNState.TRANSFER, ITDConstants.VH_MGN_TRANSFER + 5/255f);

        if (openClaw) {
            clawServo.open();
        }

        stopGyro();
    }

    public void transfer(float MGNFinetune) {
        wristServo.setCurrentState(DepoWristServo.WristState.TRANSFER);
        turretServo.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        armServo.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        tiltServo.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        MGNServo.MGNTransferFinetune(MGNFinetune);
        stopGyro();
    }

    public void clipSpec() {
        clawServo.close();
        tiltServo.specDepoDownFinal();
        armServo.specDepoDownFinal();
        MGNServo.specDepoDownFinal();
        delays.add(new Delay(500, clawServo::open));
    }

    public void setUseGyro(boolean useGyro) {
        this.useGyro = useGyro;
    }
}
