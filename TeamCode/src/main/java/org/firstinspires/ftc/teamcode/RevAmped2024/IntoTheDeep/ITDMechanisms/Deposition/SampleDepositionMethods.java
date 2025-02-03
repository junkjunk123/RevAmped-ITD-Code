package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

public class SampleDepositionMethods {
    private final DelayManager delays;
    private final RobotRevampedITD robot;
    private ITDRevAmpedGamepad gamepad1;
    private ITDRevAmpedGamepad gamepad2;
    private final DepositionArm depositionArm;
    private final GyroHandler gyro;
    private final IntakeFourbar intakeFourbar;

    public SampleDepositionMethods(GyroHandler gyro, DepositionArm depositionArm, RobotRevampedITD robot, DelayManager delays, IntakeFourbar intakeFourbar) {
        this.robot = robot;
        this.delays = delays;
        this.gyro = gyro;
        this.depositionArm = depositionArm;
        this.intakeFourbar = intakeFourbar;
    }

    public enum WristPosition {
        LEFT,
        RIGHT,
        PERPENDICULAR,
        REST
    }

    public SampleDepositionMethods(DepositionArm depositionArm, GyroHandler gyro, RobotRevampedITD robot, DelayManager delays, ITDRevAmpedGamepad gamepad1, ITDRevAmpedGamepad gamepad2, IntakeFourbar intakeFourbar) {
        this.delays = delays;
        this.robot = robot;
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
        this.gyro = gyro;
        this.depositionArm = depositionArm;
        this.intakeFourbar = intakeFourbar;
    }

    public void highBasketDepo() {
        gamepad1.sendLEDS(robot.allianceColorToDetectionColor());
        gamepad2.sendLEDS(robot.allianceColorToDetectionColor());
        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_HIGH_BASKET);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> depositionArm.basketDeposition(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_LOW_BASKET) < 25)));
    }

    public void lowBasketDepo() {
        gamepad1.sendLEDS(robot.allianceColorToDetectionColor());
        gamepad2.sendLEDS(robot.allianceColorToDetectionColor());
        robot.setCycleState(RobotRevampedITD.CycleState.LOW_BASKET_DEPO);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_LOW_BASKET);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> depositionArm.basketDeposition(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_LOW_BASKET) < 25)));
    }

    public void closeClaw() {
        if (robot.getCycleState() != RobotRevampedITD.CycleState.NEUTRAL && robot.getCycleState() != RobotRevampedITD.CycleState.SAMPLE_INTAKE) {
            if (robot.getCycleState() != RobotRevampedITD.CycleState.TRANSFER) {
                robot.depoClaw.close();
            } else {
                robot.depoClaw.looseClose();
            }
        }
    }

    public void retractVSlides() {
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.TRANSFER);
        robot.vslides.retract();
    }


    public void collapseFromBasketDeposit() {
        gyro.stop();
        robot.setSpecimen(false);
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
        robot.intakeTrapdoor.close();

        if (robot.depoWrist.getCurrentState() != DepoWristServo.WristState.TRANSFER || robot.depoTurret.getCurrentState() != DepoTurretServo.TurretState.NEUTRAL) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
            delays.add(new Delay(250, () -> {
                retractVSlides();
                depositionArm.resetDepoArm();
            }));
        } else {
            retractVSlides();
            depositionArm.resetDepoArm();
        }
    }

    public void clawToggle() {
        if (robot.depoClaw.getCurrentState() == DepoClawServo.ClawState.OPEN) {
            closeClaw();
        } else if (robot.getCycleState() != RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER && robot.getCycleState() != RobotRevampedITD.CycleState.SPECIMEN_INTAKE) {
            robot.depoClaw.open();
        } else {
            robot.depoClaw.specimenIntake();
        }
    }

    public void joystickToWristPosition(float x, float y) {
        if (robot.getCycleState() != RobotRevampedITD.CycleState.SAMPLE_INTAKE && robot.getCycleState() != RobotRevampedITD.CycleState.TRANSFER
                && robot.getCycleState() != RobotRevampedITD.CycleState.NEUTRAL) {
            if (y >= 0.85f) {
                if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP) {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.HIGH_RUNG);
                } else {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.BASKET);
                }

                gyro.stop();
            } else if (y <= -0.85f) {
                robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            } else if (x <= -0.85f) {
                if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP) {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.RIGHT_RUNG);
                } else {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.RIGHT_BASKET);
                }

                gyro.stop();
            }
            if (x >= 0.85f) {
                if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP) {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.LEFT_RUNG);
                } else {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.LEFT_BASKET);
                }

                gyro.stop();
            }
        }
    }

    public void gyroToggle() {
        if (gyro.getCurrentState() == GyroHandler.GyroState.RUNG_DOWN) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.HIGH_RUNG);
            robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        } else if (gyro.getCurrentState() == GyroHandler.GyroState.BASKET_MIDDLE || gyro.getCurrentState() == GyroHandler.GyroState.BASKET_RIGHT || gyro.getCurrentState() == GyroHandler.GyroState.BASKET_LEFT) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.BASKET);
            robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        } else if (gyro.getCurrentState() == GyroHandler.GyroState.SPECIMEN_INTAKE) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
        } else if (robot.depoWrist.getCurrentState() == DepoWristServo.WristState.BASKET) {
            gyro.start(GyroHandler.GyroState.BASKET_MIDDLE);
        } else if (robot.depoWrist.getCurrentState() == DepoWristServo.WristState.HIGH_RUNG) {
            gyro.start(GyroHandler.GyroState.RUNG_DOWN);
        } else if (robot.depoArm.getCurrentState() == DepoArmServo.ArmState.SPECIMEN_INTAKE) {
            gyro.start(GyroHandler.GyroState.SPECIMEN_INTAKE);
        }
    }

    public void update() {
        joystickToWristPosition(gamepad2.left_stick_x, -gamepad2.left_stick_y);
    }

    public void giveToHumanPlayerToNeutral() {
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
    }

    public void gyroBasketRight() {
        gyro.start(GyroHandler.GyroState.BASKET_RIGHT);
    }

    public void gyroBasketLeft() {
        gyro.start(GyroHandler.GyroState.BASKET_LEFT);
    }

    public void basketGyro() {
        if (gyro.getCurrentState() != GyroHandler.GyroState.BASKET_MIDDLE) {
            gyro.start(GyroHandler.GyroState.BASKET_MIDDLE);
        } else {
            gyro.stop();
        }
    }

    public void stopGyro() {
        gyro.stop();
    }
}
