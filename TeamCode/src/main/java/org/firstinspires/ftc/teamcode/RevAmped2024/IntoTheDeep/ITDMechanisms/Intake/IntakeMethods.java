package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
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
    private boolean hasSample = false;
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

        if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.OPEN && (robot.depoArm.getCurrentState() == DepoArmServo.ArmState.TRANSFER || robot.depoArm.getCurrentState() == DepoArmServo.ArmState.NEUTRAL) && robot.vSwitch.isTouch()) {
            robot.hslides.runToPosition(position);
        } else {
            robot.hslides.runToPosition(position);
        }
    }

    public void edgeSampleIntake() {
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        extend(ITDConstants.HSLIDES_EDGE_SAMPLES, IntakeFourbar.FourbarState.EDGE_SAMPLES);
        hasSample = false;
        robot.depoClaw.open();
        robot.intakeTrapdoor.close();
        robot.intake.setPower(1f);
    }

    public void transfer() {
        if (robot.hslides.getCurrentState() == hSlideMotor.HslideState.OUT) {
            depositionArm.transfer();
        }

        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.depoClaw.open();
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.TRANSFER);
        delays.add(new Delay(intakeFourbar::transferComplete, robot.intakeTrapdoor::open));
        delays.add(new Delay(500, () -> {
            if (robot.intake.getPower() != 0f) {
                robot.intake.setPower(0.8f);
            }
        }));
        delays.add(new Delay(200, () -> robot.hslides.retract(this::resetHslides)));
    }

    private void resetHslides() {
        delays.add(new Delay(100, () -> robot.intake.setPower(0f)));

        /*
        if (!robot.isAllianceSpecificIntakeOnly()) {

         */
        depositionArm.transfer();
        delays.add(new Delay(125, () -> {
            robot.depoClaw.looseClose();
            if (robot.depoClaw.hasSample()) {
                gamepad_1.rumble();
                gamepad_2.rumble();
            }
        }));
        //}
    }

    public void fullExtend() {
        extend(ITDConstants.HSLIDES_MAX);
    }

    public void intakeWithoutDelay() {
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        hasSample = false;
        robot.depoClaw.open();
        robot.intakeTrapdoor.close();
        intakeFourbar.intake();
        robot.intake.setPower(1f);
    }

    public void intakeEdgeSamples() {
        robot.depoClaw.open();
        robot.intakeTrapdoor.close();
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.EDGE_SAMPLES);
        robot.intake.setPower(1f);
    }

    public void checkSampleColor() {
        ITDColorSensor.DetectionColor sampleColor = robot.colorSensor.getColor();
        RobotRevampedITD.AllianceColor allianceColor = robot.getAllianceColor();

        if (!robot.isAllianceSpecificIntakeOnly()) {
            if (((allianceColor == RobotRevampedITD.AllianceColor.Red) && (sampleColor == ITDColorSensor.DetectionColor.Blue)) ||
                    ((allianceColor == RobotRevampedITD.AllianceColor.Blue) && (sampleColor == ITDColorSensor.DetectionColor.Red))) {
                robot.intakeTrapdoor.dropSample(delays, robot.intake);
            } else if (!(sampleColor == ITDColorSensor.DetectionColor.None) && !(allianceColor == RobotRevampedITD.AllianceColor.None)) {
                hasSample = true;
                delays.add(new Delay(300, () -> robot.intake.setPower(-0.5f)));

                if (gamepad_1 != null && gamepad_2 != null) {
                    gamepad_1.sendGamepadSignals(new RGBValue(1, 1, 1));
                    gamepad_2.sendGamepadSignals(new RGBValue(1, 1, 1));
                }

                delays.add(new Delay(100, this::transfer));
            }
        } else {
            if (((allianceColor == RobotRevampedITD.AllianceColor.Red) && (sampleColor == ITDColorSensor.DetectionColor.Blue)) ||
                    ((allianceColor == RobotRevampedITD.AllianceColor.Blue) && (sampleColor == ITDColorSensor.DetectionColor.Red)) ||
                    sampleColor == ITDColorSensor.DetectionColor.Yellow) {
                robot.intakeTrapdoor.dropSample(delays, robot.intake);
                gamepad_1.sendLEDS(robot.allianceColorToDetectionColor());
                gamepad_2.sendLEDS(robot.allianceColorToDetectionColor());
            } else if (!(sampleColor == ITDColorSensor.DetectionColor.None) && !(allianceColor == RobotRevampedITD.AllianceColor.None)) {
                hasSample = true;
                delays.add(new Delay(300, () -> robot.intake.setPower(-0.5f)));

                if (gamepad_1 != null && gamepad_2 != null) {
                    gamepad_1.sendGamepadSignals(new RGBValue(1, 1, 1));
                    gamepad_2.sendGamepadSignals(new RGBValue(1, 1, 1));
                }

                delays.add(new Delay(100, this::transfer));
            }
        }
    }

    public void update() {
        if (robot.intake.getPower() > 0f && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.TRANSFER) {
            checkSampleColor();
        }
    }

    public void intakeDown() {
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        hasSample = false;
        robot.depoClaw.open();
        robot.intakeTrapdoor.close();
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.INTAKE);
        robot.intake.setPower(1f);
    }

    public void intakeMiddle() {
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        hasSample = false;
        robot.depoClaw.open();
        robot.intakeTrapdoor.close();
        intakeFourbar.middlePosition();
    }

    public void manualTransfer(float VHFinetune) {
        if (robot.hslides.getCurrentState() == hSlideMotor.HslideState.IN) {
            robot.depoClaw.open();
            robot.hslides.stop();
            robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            robot.hslides.stop();
            robot.intake.setPower(0f);
            depositionArm.transfer(VHFinetune);
            delays.add(new Delay(250, () -> {
                robot.depoClaw.looseClose();
                gamepad_1.rumble();
                gamepad_2.rumble();
            }));
        } else {
            transfer();
        }
    }
}