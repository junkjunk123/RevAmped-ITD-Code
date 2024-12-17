package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.Hardware.HwServo;
import revAmped.components.MathUtil.RGBValue;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;

public class SampleDepositionMethods {
    private final DelayManager delays;
    private final RobotRevampedITD robot;
    private ITDRevAmpedGamepad gamepad1;
    private ITDRevAmpedGamepad gamepad2;
    private final DepositionArm depositionArm;

    public SampleDepositionMethods(RobotRevampedITD robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
        depositionArm = new DepositionArm(robot.depoClaw, robot.depoTilt, robot.depoArm, robot.depoWrist, robot.VHSlide, delays);
    }

    public enum WristPosition {
        LEFT,
        RIGHT,
        PERPENDICULAR,
        REST
    }

    public SampleDepositionMethods(RobotRevampedITD robot, DelayManager delays, ITDRevAmpedGamepad gamepad1, ITDRevAmpedGamepad gamepad2) {
        this.delays = delays;
        this.robot = robot;
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
        depositionArm = new DepositionArm(robot.depoClaw, robot.depoTilt, robot.depoArm, robot.depoWrist, robot.VHSlide, delays);
    }

    public void highBasketDepo() {
        gamepad1.sendLEDS(robot.allianceColorToDetectionColor());
        gamepad2.sendLEDS(robot.allianceColorToDetectionColor());
        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_HIGH_BASKET);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> depositionArm.basketDeposition(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_HIGH_BASKET) < 25)));
    }

    public void lowBasketDepo() {
        gamepad1.sendLEDS(robot.allianceColorToDetectionColor());
        gamepad2.sendLEDS(robot.allianceColorToDetectionColor());
        robot.setCycleState(RobotRevampedITD.CycleState.LOW_BASKET_DEPO);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_LOW_BASKET);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> depositionArm.basketDeposition(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_HIGH_BASKET) < 25)));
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
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        robot.vslides.retract();
    }


    public void collapseFromRungDeposit() {
        if (robot.depoWrist.getCurrentState() != DepoWristServo.WristState.TRANSFER || robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.CLOSED) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            robot.depoClaw.close();
            robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
            delays.add(new Delay(300, () -> {retractVSlides(); depositionArm.resetDepoArm();}));
        } else {
            retractVSlides();
            depositionArm.resetDepoArm();
        }
    }

    public void collapseFromBasketDeposit() {
        if (robot.depoWrist.getCurrentState() != DepoWristServo.WristState.TRANSFER || robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.CLOSED) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            delays.add(new Delay(180, () -> {retractVSlides(); depositionArm.resetDepoArm();}));
        } else {
            retractVSlides();
            depositionArm.resetDepoArm();
        }
    }

    public void clawToggle() {
        if (robot.depoClaw.getCurrentState() == DepoClawServo.ClawState.OPEN) {
            closeClaw();
        } else {
            robot.depoClaw.open();
        }
    }

    public void collapse() {
        if (robot.isSpecimen()) {
            collapseFromRungDeposit();
        } else {
            collapseFromBasketDeposit();
        }

        robot.setSpecimen(false);
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);

        if (gamepad1 != null && gamepad2 != null) {
            gamepad1.setLED(0, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
            gamepad2.setLED(0,0,0,Gamepad.LED_DURATION_CONTINUOUS);
        }

        robot.intakeTrapdoor.close();
    }

    public void JoystickToWristPosition(float x, float y) {
        if (robot.getCycleState() != RobotRevampedITD.CycleState.SAMPLE_INTAKE || robot.getCycleState() != RobotRevampedITD.CycleState.TRANSFER
            || robot.getCycleState() != RobotRevampedITD.CycleState.NEUTRAL) {
            if (y >= 0.85f) {
                if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO) {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.HIGH_RUNG);
                } else {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.BASKET);
                }
            } else if (y <= -0.85f) {
                robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            } else if (x <= -0.85f) {
                if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO) {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.RIGHT_RUNG);
                } else {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.RIGHT_BASKET);
                }
            }
            if (x >= 0.85f) {
                if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO) {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.LEFT_RUNG);
                } else {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.LEFT_BASKET);
                }
            }
        }
    }

    public void gyroToggle() {
        if (robot.depoWrist.getCurrentState() == DepoWristServo.WristState.GYRO_RUNG) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.HIGH_RUNG);
        } else if (robot.depoWrist.getCurrentState() == DepoWristServo.WristState.GYRO_BASKET) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.BASKET);
        } else if (robot.depoWrist.getCurrentState() == DepoWristServo.WristState.BASKET) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.GYRO_BASKET);
        } else if (robot.depoWrist.getCurrentState() == DepoWristServo.WristState.HIGH_RUNG) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.GYRO_RUNG);
        }
    }

    public void update() {

    }
}
