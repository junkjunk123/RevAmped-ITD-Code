package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.time.chrono.IsoChronology;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.MathUtil.RGBValue;

public class IntakeMethods {
    private final RobotRevampedITD robot;
    private final DelayManager delays;
    private ITDRevAmpedGamepad gamepad_1;
    private ITDRevAmpedGamepad gamepad_2;
    private final DepositionArm depositionArm;
    private final IntakeFourbar intakeFourbar;
    private boolean atSideOfSub = true;
    private boolean colorSensor = true;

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
        depositionArm = new DepositionArm(robot, delays);
        intakeFourbar = new IntakeFourbar(robot.intakeArm, robot.intakeTilt, robot.intakeTrapdoor, delays);
    }

    public void extend(int position) {
        extend(position, IntakeFourbar.FourbarState.MIDDLE);
    }

    public void extend(int position, IntakeFourbar.FourbarState fourbarState) {
        robot.intakeTrapdoor.close();
        intakeFourbar.setCurrentState(fourbarState);
        robot.hslides.runToPosition(position);
    }

    public void edgeSampleIntake() {
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.EDGE_SAMPLES);
        clawOpenForIntake();
        robot.intakeTrapdoor.close();
        colorSensor = true;
        robot.intake.setPower(1f);
    }

    public void transfer() {
        colorSensor = true;
        robot.vslides.startTransfer();
        depositionArm.transfer();
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);

        if (atSideOfSub) {
            robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
            delays.add(new Delay(() -> robot.intakeArm.reached(IntakeFourbarArmServo.IntakeVoltageState.PAST_MIDDLE_UP), () -> {
                robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
                robot.hslides.retract(() -> delays.add(new Delay(() -> robot.intakeArm.reached(IntakeFourbarArmServo.IntakeVoltageState.TRANSFER), () -> delays.add(new Delay(100, () -> {
                    robot.intake.setPower(0.4f);
                    clawGrabSample(false);
                    delays.add(new Delay(50, robot.intakeTrapdoor::open));
                })))));
            }));
        } else {
            intakeFourbar.middlePosition();
            delays.add(new Delay(() -> robot.intakeArm.reached(IntakeFourbarArmServo.IntakeVoltageState.PAST_MIDDLE_UP), () -> {
                robot.intake.setPower(-0.6f);
                delays.add(new Delay(400, robot.intake::stop));
            }));
        }
    }

    public void transferNoHslides() {
        colorSensor = true;
        robot.vslides.startTransfer();
        depositionArm.transfer();
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);

        if (atSideOfSub) {
            intakeFourbar.transfer();
            delays.add(new Delay(200, robot.intake::stop));
            delays.add(new Delay(() -> robot.intakeArm.reached(IntakeFourbarArmServo.IntakeVoltageState.TRANSFER), () -> delays.add(new Delay(100, this::clawGrabSample))));
        } else {
            intakeFourbar.middlePosition();
            delays.add(new Delay(200, robot.intake::stop));
        }
    }

    public void clawGrabSample() {
        clawGrabSample(true);
    }

    public void clawGrabSample(boolean openTrapdoor) {
        atSideOfSub = true;
        robot.depoClaw.looseClose();
        Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
            gamepad_1.rumble();
            gamepad_2.rumble();

            if (openTrapdoor) {
                robot.intakeTrapdoor.open();
            }

            robot.intake.stop();
            robot.vslides.stopTransfer(true);
        });
        clawDelay.setMaxTimeToRun(300);
        delays.add(clawDelay);
    }

    public void fullExtend() {
        extend(ITDConstants.HSLIDES_MAX);
    }

    public void intakeEdgeSamples() {
        colorSensor = true;
        clawOpenForIntake();
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.EDGE_SAMPLES);
        robot.intake.setPower(1f);
    }

    public void checkSampleColor() {
        DetectionColor sampleColor = robot.colorSensor.getColor();

        if (!robot.isAllianceSpecificIntakeOnly()) {
            if (robot.correctColor(sampleColor) && sampleColor != DetectionColor.None) {
                robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
                colorSensor = false;
                if (gamepad_1 != null && gamepad_2 != null) {
                    gamepad_1.sendGamepadSignals(new RGBValue(1, 1, 1));
                    gamepad_2.sendGamepadSignals(new RGBValue(1, 1, 1));
                }

                if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.IN) {
                    delays.add(new Delay(150, () -> robot.intake.setPower(-1f)));
                    transfer();
                } else {
                    transferNoHslides();
                }
            } else if (robot.getAllianceColor() != RobotRevampedITD.AllianceColor.None && sampleColor != DetectionColor.None) {
                colorSensor = false;
                if (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.INTAKE) {
                    robot.intakeTrapdoor.dropSample(robot.colorSensor, robot.intake, () -> colorSensor = true);
                } else {
                    intakeFourbar.middlePosition();
                    delays.add(new Delay(200, () -> robot.intakeTrapdoor.spitSample(robot.intake, () -> colorSensor = true)));
                }
            }
        } else {
            if (sampleColor == robot.allianceColorToDetectionColor() && sampleColor != DetectionColor.None) {
                robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
                colorSensor = false;
                if (gamepad_1 != null && gamepad_2 != null) {
                    gamepad_1.sendGamepadSignals(new RGBValue(1, 1, 1));
                    gamepad_2.sendGamepadSignals(new RGBValue(1, 1, 1));
                }

                if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.IN) {
                    delays.add(new Delay(150, () -> robot.intake.setPower(-1f)));
                    transfer();
                } else {
                    transferNoHslides();
                }
            } else if (robot.getAllianceColor() != RobotRevampedITD.AllianceColor.None && sampleColor != DetectionColor.None) {
                colorSensor = false;
                if (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.INTAKE) {
                    robot.intakeTrapdoor.dropSample(robot.colorSensor, robot.intake, () -> colorSensor = true);
                } else {
                    intakeFourbar.middlePosition();
                    delays.add(new Delay(200, () -> robot.intakeTrapdoor.spitSample(robot.intake, () -> colorSensor = true)));
                }
            }
        }
    }

    public void update() {
        if (colorSensor && robot.intake.getPower() > 0f && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE && (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.INTAKE || intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.EDGE_SAMPLES) && robot.getAllianceColor() != RobotRevampedITD.AllianceColor.None) {
            checkSampleColor();
        }
    }

    public void intakeDown() {
        colorSensor = true;
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        clawOpenForIntake();
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.INTAKE);
        robot.intake.setPower(1f);
    }

    public void toggleAtSideOfSub() {
         atSideOfSub = !atSideOfSub;
         gamepad_1.rumble();
         gamepad_2.rumble();
    }

    public void clawOpenForIntake() {
        if (robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN && !robot.depoArm.belowMGNS()) {
            robot.depoClaw.open();
        }
    }
}