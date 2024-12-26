package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

public class SpecimenMethods {
    private RobotRevampedITD robot;
    private DelayManager delays;
    private DepositionArm depositionArm;
    private final ITDRevAmpedGamepad gamepad1;
    private final ITDRevAmpedGamepad gamepad2;

    public SpecimenMethods(RobotRevampedITD robot, DelayManager delays, ITDRevAmpedGamepad gamepad1, ITDRevAmpedGamepad gamepad2) {
        this.robot = robot;
        this.delays = delays;
        this.gamepad1 = gamepad1;
        this.gamepad2 = gamepad2;
        depositionArm = new DepositionArm(robot.depoClaw, robot.depoTilt, robot.depoArm, robot.depoWrist, robot.VHSlide, delays);
    }

    public void specimenRungDepo(boolean useVHSlides) {
        gamepad1.sendLEDS(robot.allianceColorToDetectionColor());
        gamepad2.sendLEDS(robot.allianceColorToDetectionColor());
        if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_INTAKE) {
            robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG);
            delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> {
                robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO);
                specimenRungDepo(useVHSlides);
            }));
        } else {
            robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO);
            robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG);

            if (useVHSlides) {
                robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
            }

            delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, depositionArm::specimenDeposit));
        }
    }

    private void specimenIntakeArmExtension() {
        depositionArm.specimenIntake();
        delays.add(new Delay(500,() -> retractVSlides(robot.depoClaw::open)));
    }

    public void specimenIntake() {
        gamepad1.sendLEDS(robot.allianceColorToDetectionColor());
        gamepad2.sendLEDS(robot.allianceColorToDetectionColor());
        if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO) {
            if (robot.depoClaw.getCurrentState() == DepoClawServo.ClawState.CLOSED) {
                robot.depoClaw.open();
                delays.add(new Delay(300, () -> {
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                    robot.depoClaw.close();
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN + 50);
                    delays.add(new Delay(500, this::specimenIntakeArmExtension));
                }));
            } else {
                robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                robot.depoClaw.close();
                robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN + 50);
                delays.add(new Delay(500, this::specimenIntakeArmExtension));
            }
        } else if (robot.getCycleState() != RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER) {
            robot.depoClaw.close();
            specimenIntakeArmExtension();
        } else {
            retractVSlides(true);
        }

        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_INTAKE);
        robot.setSpecimen(true);
    }

    public void retractVSlides() {
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        robot.vslides.retract();
    }

    public void retractVSlides(boolean transfer) {
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        robot.vslides.retract();
    }

    public void retractVSlides(Runnable action) {
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        robot.vslides.retract(action);
    }

    public void giveToHumanPlayer() {
        robot.depoClaw.setCurrentState(DepoClawServo.ClawState.LOOSE_CLOSED, ITDConstants.DEPO_CLAW_SUPER_LOOSE);
        gamepad1.sendLEDS(robot.allianceColorToDetectionColor());
        gamepad2.sendLEDS(robot.allianceColorToDetectionColor());
        robot.setCycleState(RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER);
        depositionArm.giveToHumanPlayer();
    }

    public void update() {

    }

    public void collapseFromRungDeposit() {
        robot.setSpecimen(false);
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);

        robot.intakeTrapdoor.close();
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);

        if (robot.depoWrist.getCurrentState() != DepoWristServo.WristState.TRANSFER || robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.CLOSED) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            robot.depoClaw.close();
            robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
            depositionArm.resetDepoArm();
            retractVSlides();
            /*
            delays.add(new Delay(300, depositionArm::resetDepoArm));
            delays.add(new Delay(300, this::retractVSlides));

             */
        } else {
            retractVSlides();
            depositionArm.resetDepoArm();
        }
    }

    public void giveToHumanPlayerToNeutral() {
        robot.setSpecimen(false);
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        robot.intakeTrapdoor.close();
        robot.depoClaw.close();
        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
    }
}
