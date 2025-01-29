package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

public class SpecimenMethods {
    private final RobotRevampedITD robot;
    private final DelayManager delays;
    private final DepositionArm depositionArm;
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
            robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP);
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.AUTO_RUNG_ARM_FINAL);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_FINAL);
            robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
            delays.add(new Delay(200, () -> {
                if (useVHSlides) {
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                }
            }));
        }
    }

    public void downClip() {
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_INITIAL);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_AUTO_RUNG_DEPO);
        robot.vslides.runToPosition(200);
        delays.add(new Delay(200, robot.depoClaw::open));
    }

    public void downClipToUpClip() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_UP_CLIP);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG + 50);
        depositionArm.specimenDeposit();
    }

    public void upClipToDownClip() {
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.DOWN_CLIP);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.AUTO_RUNG_ARM_FINAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_FINAL);
    }

    private void specimenIntakeArmExtension() {
        depositionArm.specimenIntake();
        delays.add(new Delay(500,() -> retractVSlides(robot.depoClaw::open)));
    }

    public void specimenIntake() {
        gamepad1.sendLEDS(robot.allianceColorToDetectionColor());
        gamepad2.sendLEDS(robot.allianceColorToDetectionColor());

        if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP || robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO_UP_CLIP) {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);

            if (robot.depoClaw.getCurrentState() == DepoClawServo.ClawState.CLOSED) {
                robot.depoClaw.open();
                robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                delays.add(new Delay(300, () -> {
                    robot.depoClaw.close();
                    depositionArm.specimenIntake();
                    robot.vslides.retract(() -> robot.depoClaw.specimenOpen());
                }));
            } else {
                robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                delays.add(new Delay(300, () -> {
                    robot.depoClaw.close();
                    depositionArm.specimenIntake();
                    robot.vslides.retract(() -> robot.depoClaw.specimenOpen());
                }));
            }
        } else if (robot.getCycleState() == RobotRevampedITD.CycleState.NEUTRAL || robot.getCycleState() == RobotRevampedITD.CycleState.TRANSFER) {
            robot.depoClaw.close();
            depositionArm.specimenIntake();
        } else if (robot.getCycleState() == RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER){
            retractVSlides(true);
        }

        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_INTAKE);
        robot.setSpecimen(true);
    }

    public void retractVSlides() {
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
        //robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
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

        if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.CLOSED) {
            if (robot.depoWrist.getCurrentState() != DepoWristServo.WristState.TRANSFER) {
                robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
                robot.depoClaw.close();
                delays.add(new Delay(200, () -> {
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
                    depositionArm.resetDepoArm();
                    delays.add(new Delay(200, this::retractVSlides));
                }));
            } else {
                robot.depoClaw.close();
                robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
                depositionArm.resetDepoArm();
                delays.add(new Delay(400, this::retractVSlides));
            }
        } else {
            robot.depoClaw.open();
            delays.add(new Delay(300, this::collapseFromRungDeposit));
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
