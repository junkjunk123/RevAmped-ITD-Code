package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;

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
            robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN+50);
            delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, this::specimenIntakeArmExtension));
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
        gamepad1.sendLEDS(robot.allianceColorToDetectionColor());
        gamepad2.sendLEDS(robot.allianceColorToDetectionColor());
        robot.setCycleState(RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN + 50);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> {depositionArm.giveToHumanPlayer();}));
    }

    public void update() {

    }
}
