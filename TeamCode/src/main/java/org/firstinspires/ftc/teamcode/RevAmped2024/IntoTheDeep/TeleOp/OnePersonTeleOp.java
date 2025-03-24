package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.GyroHandler;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.SampleDepositionMethods;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.SpecimenMethods;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang.HangMethods;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang.PTOServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeMethods;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;

import revAmped.components.CommandScheduler.Delay;

@TeleOp(name = "OnePersonTeleOp", group = "Game")
public class OnePersonTeleOp extends ITDRevAmpedOpMode {
    private RobotRevampedITD robot;
    private IntakeMethods intake;
    private SampleDepositionMethods sampleDepoMethods;
    private SpecimenMethods specimenMethods;
    private ITDRevAmpedGamepad gamepad_1;
    private ITDRevAmpedGamepad gamepad_2;
    private GyroHandler gyro;
    private HangMethods hang;
    private IntakeFourbar intakeFourbar;

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.TELEOP_TEST;
    }

    @Override
    public void RevAmpedInit() {
        gamepad_1 = new ITDRevAmpedGamepad(gamepad1, 0.3f);
        gamepad_2 = new ITDRevAmpedGamepad(gamepad2, 0.3f);
        gamepad1.reset();
        gamepad2.reset();
        robot = new RobotRevampedITD(this, AllianceColorInstance.getAllianceColor(), AllianceColorInstance.getStartPose());
        gamepad_1.sendLEDS(robot.allianceColorToDetectionColor());
        gamepad_2.sendLEDS(robot.allianceColorToDetectionColor());
    }

    @Override
    public void RevAmpedStart() {
        robot.init();
        gyro = new GyroHandler(robot.pinpoint, robot.depoWrist, robot.depoTurret);
        DepositionArm depositionArm = new DepositionArm(gyro, robot.depoClaw, robot.depoTilt, robot.depoArm, robot.depoWrist, robot.VHSlide, robot.depoTurret, scheduler.delays);
        intakeFourbar = new IntakeFourbar(robot.intakeArm, robot.intakeTilt, robot.intakeTrapdoor, scheduler.delays);
        intake = new IntakeMethods(depositionArm, robot, scheduler.delays, gamepad_1, gamepad_2, intakeFourbar);
        sampleDepoMethods = new SampleDepositionMethods(depositionArm, gyro, robot, scheduler.delays, gamepad_1, gamepad_2, intakeFourbar);
        specimenMethods = new SpecimenMethods(depositionArm, gyro, robot, scheduler.delays, gamepad_1, gamepad_2, intakeFourbar);
        hang = new HangMethods(robot, scheduler.delays);
    }

    @Override
    public void RevAmpedLoop() {
        // Arcade Drive
        // The 3rd and 4th parameters can be tuned to driver's preference.
        // The 3rd parameter changes the minimum the joystick should move in order to count.
        // The 4th parameter changes the angle between the joysticks to create better strafing and combat unwanted strafing.
        // The 5th parameter is the maxPower (from 0 to 1, keep at 1 unless special cases)
        robot.drive.arcadeDrive(gamepad_1, false, 0.5f, 0.15f, (float) Math.tan(Math.toRadians(15)), 1f, gamepad_1.y.isToggled());

        //Change alliance colors (for intake)
        if (gamepad_1.dpad_down.isPress()) {
            AllianceColorInstance.handleAllianceColor(robot, gamepad_1, gamepad_2);
        }

        //Extend Hslide
        if (gamepad_1.left_bumper.isPress()) {
            intake.fullExtend();
        }

        //Intake Goes Down
        if (gamepad_1.b.isPress() && (robot.getCycleState() != RobotRevampedITD.CycleState.LOW_BASKET_DEPO && robot.getCycleState() != RobotRevampedITD.CycleState.HIGH_BASKET_DEPO)) {
            if (intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE) {
                intake.intakeDown();
            } else {
                intakeFourbar.teleopClearing();
                robot.intake.setPower(-0.7f);
            }
        }

        //High Basket Drop Depo
        if (gamepad_1.dpad_up.isPress() && !robot.isSpecimen()) {
            sampleDepoMethods.highBasketDepo();
        }

        //Low Basket Drop Depo
        else if (gamepad_1.dpad_right.isPress() && !robot.isSpecimen()) {
            sampleDepoMethods.lowBasketDepo();
        }

        //Specimen Deposit
        else if (gamepad_1.dpad_left.isPress()) {
            if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_INTAKE || robot.getCycleState() == RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER) {
                specimenMethods.specimenRungDepo(true);
            } else if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP) {
                specimenMethods.downClipToUpClip();
            } else if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO_UP_CLIP) {
                specimenMethods.upClipToDownClip();
            } else {
                robot.swapAllianceSpecificIntakeOnly();
                gamepad_1.rumble();
                gamepad_2.rumble();
            }
        } else if (gamepad_1.dpad_down.isPress()) {
            specimenMethods.giveToHumanPlayer();
        }

        //Toggle Claw
        if (gamepad_1.a.isPress()) {
            if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP) {
                specimenMethods.downClip();
            } else {
                robot.clawToggle();

                if (robot.getCycleState() == RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER && robot.depoClaw.getCurrentState() == DepoClawServo.ClawState.OPEN) {
                    robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_INTAKE);
                } else if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_INTAKE && robot.depoClaw.getCurrentState() == DepoClawServo.ClawState.CLOSED) {
                    Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                        specimenMethods.prepForSpecDepo();
                        scheduler.delays.add(400, () -> specimenMethods.specimenRungDepo(true));
                    });
                    clawDelay.setCancelation(500, robot.depoClaw::specimenIntake);
                    scheduler.delays.add(clawDelay);
                }
            }
        }

        //Specimen Intake
        if (gamepad_1.x.isPress() && (robot.depoClaw.getCurrentState() == DepoClawServo.ClawState.OPEN || robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_INTAKE)) {
            if (robot.getCycleState() != RobotRevampedITD.CycleState.SPECIMEN_INTAKE) {
                specimenMethods.specimenIntake();
            } else {
                robot.vslides.retract();
                robot.depoClaw.open();
            }
        } else if (gamepad_1.x.isPress()) {
            specimenMethods.giveToHumanPlayer();
        }

        //Transfer/Collapse
        if (gamepad_1.y.isPress()) {
            if (robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE || robot.hslides.getCurrentState() == hSlideMotor.HslideState.OUT) {
                intake.transfer();
            } else if (robot.getCycleState() == RobotRevampedITD.CycleState.LOW_BASKET_DEPO || robot.getCycleState() == RobotRevampedITD.CycleState.HIGH_BASKET_DEPO || ((robot.getCycleState() == RobotRevampedITD.CycleState.TRANSFER || robot.getCycleState() == RobotRevampedITD.CycleState.NEUTRAL) && robot.vslides.getTargetPosition() != 0)) {
                sampleDepoMethods.collapseFromBasketDeposit();
            } else if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP || robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_DEPO_UP_CLIP) {
                specimenMethods.collapseFromRungDeposit();
            } else if (robot.getCycleState() == RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER || robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_INTAKE) {
                specimenMethods.giveToHumanPlayerToNeutral();
            } else if (robot.intakeArm.getCurrentState() != IntakeFourbarArmServo.IntakeArmState.TRANSFER) {
                intake.transfer();
            }
        }

        if (gamepad_1.right_trigger_button.isPress()) {
            intake.edgeSampleIntake();
        }

        //Outtake
        if (gamepad_1.left_bumper.isTrue() && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.TRANSFER) {
            robot.intakeTrapdoor.unlockSample();
            robot.intake.setPower(-0.7f);
        } else if (gamepad_1.left_bumper.isReleased()) {
            robot.intake.setPower(0f);
            robot.intakeTrapdoor.close();
        }

        if (gamepad_1.left_trigger_button.isTrue()) {
            robot.intake.setPower(1f);
        }

        if (gamepad_1.left_trigger_button.isReleased()) {
            robot.intake.setPower(0f);
        }

        if (gamepad_1.left_trigger_button.isPress()) {
            robot.ptoServo.activate();
            gyro.stop();
        }
    }

    @Override
    public void update() {
        //Update Functions - Called Once at Start of Every Loop3
        robot.update(true);
        telemetry.addData("alliance",robot.getAllianceColor().name());
        telemetry.addData("allianceSpecificIntakeOnly",robot.isAllianceSpecificIntakeOnly());
        gamepad_1.update();
        gamepad_2.update();
        intake.update();
        sampleDepoMethods.update();
        specimenMethods.update();
        if (robot.ptoServo.getCurrentState() == PTOServo.PTOState.INACTIVE) {
            gyro.update();
        }
        telemetry.update();
    }

    @Override
    public void RevAmpedStop() {
        try {
            AllianceColorInstance.reset();
            robot.drive.setPowers(0, 0, 0, 0);

            if (robot != null) {
                robot.close();
            }
        } catch (Exception e) {
            //throw new RuntimeException();
        }
    }
}
