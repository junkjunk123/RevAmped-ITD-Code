package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.MathUtil.RGBValue;

public class IntakeMethods {
    private final RobotRevampedITD robot;
    private final DelayManager delays;
    private ITDRevAmpedGamepad gamepad_1;
    private ITDRevAmpedGamepad gamepad_2;
    private DepositionArm depositionArm;
    private final IntakeFourbar intakeFourbar;

    public IntakeMethods(DepositionArm depositionArm, RobotRevampedITD robot, DelayManager delays, ITDRevAmpedGamepad gamepad_1, ITDRevAmpedGamepad gamepad_2, IntakeFourbar intakeFourbar) {
        this.robot = robot;
        this.delays = delays;
        this.gamepad_1 = gamepad_1;
        this.gamepad_2 = gamepad_2;
        this.depositionArm = depositionArm;
        this.intakeFourbar = intakeFourbar;
    }

    public IntakeMethods(RobotRevampedITD robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
        intakeFourbar = new IntakeFourbar(robot.intakeArm, robot.intakeTilt, delays);
    }

    public void extend(int position) {
        extend(position, IntakeFourbar.FourbarState.MIDDLE);
    }

    public void extend(int position, IntakeFourbar.FourbarState fourbarState) {
        intakeFourbar.setCurrentState(fourbarState);
        robot.hslides.runToPosition(position);
    }

    public void edgeSampleIntake() {
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.EDGE_SAMPLES);
        robot.hslides.retract();
        robot.depoClaw.open();
        robot.intakeTrapdoor.close();
        robot.intake.setPower(1f);
    }

    public void transfer() {
        robot.vslides.startTransfer();
        depositionArm.transfer();

        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        delays.add(new Delay(500, () -> {
            if (robot.intake.getPower() != 0f) {
                robot.intake.setPower(0.8f);
            }
        }));

        /*
        //TODO: try without
        delays.addOptionalDelay(intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.EDGE_SAMPLES, new Delay(200, () -> robot.hslides.retract(this::clawGrabSample)));

         */


        if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
            double delay = 0;

            if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.OPEN) {
                delay = 250;
            }

            if (intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.TRANSFER && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE) {
                delay = 500;
            } else if (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.INTAKE) {
                delay = 750;
            }

            delays.add(new Delay(delay, this::clawGrabSample));
        } else {
            delays.addOptionalDelay(intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.EDGE_SAMPLES, new Delay(200, () -> robot.hslides.retract(this::clawGrabSample)));
        }

        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.TRANSFER);
    }

    public void clawGrabSample() {
        robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
        robot.depoClaw.looseClose();
        robot.intakeTrapdoor.open();
        Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
            gamepad_1.rumble();
            gamepad_2.rumble();
            robot.vslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            robot.intake.setPower(0f);
        });
        clawDelay.setCanceler(250, () -> {
            robot.vslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            robot.intake.setPower(0f);
        });
        delays.add(clawDelay);
    }

    public void fullExtend() {
        extend(ITDConstants.HSLIDES_MAX);
    }

    public void intakeEdgeSamples() {
        robot.depoClaw.open();
        robot.intakeTrapdoor.close();
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.EDGE_SAMPLES);
        robot.intake.setPower(1f);
    }

    public void checkSampleColor() {
        ITDColorSensor.DetectionColor sampleColor = robot.colorSensor.getColor();

        if (!robot.isAllianceSpecificIntakeOnly()) {
            if (robot.correctColor(sampleColor) || (robot.getAllianceColor() == RobotRevampedITD.AllianceColor.None && sampleColor != ITDColorSensor.DetectionColor.None)) {
                robot.intakeTrapdoor.close();
                delays.add(new Delay(300, () -> robot.intake.setPower(-0.5f)));

                if (gamepad_1 != null && gamepad_2 != null) {
                    gamepad_1.sendGamepadSignals(new RGBValue(1, 1, 1));
                    gamepad_2.sendGamepadSignals(new RGBValue(1, 1, 1));
                }

                transfer();
            } else if (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.EDGE_SAMPLES && robot.getAllianceColor() != RobotRevampedITD.AllianceColor.None && sampleColor != ITDColorSensor.DetectionColor.None) {
                robot.intakeTrapdoor.spitSample(robot.intake);
            }
        } else {
            if ((sampleColor == robot.allianceColorToDetectionColor() && sampleColor != ITDColorSensor.DetectionColor.None) || (robot.getAllianceColor() == RobotRevampedITD.AllianceColor.None && sampleColor != ITDColorSensor.DetectionColor.None)) {
                robot.intakeTrapdoor.close();
                delays.add(new Delay(300, () -> robot.intake.setPower(-0.5f)));

                if (gamepad_1 != null && gamepad_2 != null) {
                    gamepad_1.sendGamepadSignals(new RGBValue(1, 1, 1));
                    gamepad_2.sendGamepadSignals(new RGBValue(1, 1, 1));
                }

                transfer();
            } else if (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.EDGE_SAMPLES && robot.getAllianceColor() != RobotRevampedITD.AllianceColor.None && sampleColor != ITDColorSensor.DetectionColor.None) {
                robot.intakeTrapdoor.spitSample(robot.intake);
            }
        }
    }

    public void update() {
        if (robot.intake.getPower() > 0f && intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.INTAKE || intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.EDGE_SAMPLES) {
            checkSampleColor();
        }
    }

    public void intakeDown() {
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.depoClaw.open();
        robot.intakeTrapdoor.open();
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.INTAKE);
        robot.intake.setPower(1f);
    }
}