package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;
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

        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);

        if (atSideOfSub) {
            if (robot.hslideLock.getCurrentState() == hSlideLockServo.LockState.DOWN) {
                intakeFourbar.transfer();
                transferWithoutHslides();
            } else {
                delays.addOptionalDelay(intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.EDGE_SAMPLES, new Delay(200, () -> robot.hslides.retract(() -> {
                    delays.add(new Delay(150, this::clawGrabSample));
                })));
                intakeFourbar.transfer(400);
            }
        } else {
            if (robot.hslideLock.getCurrentState() == hSlideLockServo.LockState.DOWN) {
                transferWithoutHslides();
            } else {
                delays.addOptionalDelay(intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.EDGE_SAMPLES, new Delay(200, () -> robot.hslides.retract(() -> {
                    delays.add(new Delay(150, this::clawGrabSample));
                })));
            }

            intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.MIDDLE);
        }

        depositionArm.transfer();
    }

    public void transfer(float fineTune) {
        robot.vslides.startTransfer();

        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        delays.add(new Delay(500, () -> {
            if (robot.intake.getPower() != 0f) {
                robot.intake.setPower(0.8f);
            }
        }));

        if (atSideOfSub) {
            if (robot.hslideLock.getCurrentState() == hSlideLockServo.LockState.DOWN) {
                transferWithoutHslides();
            } else {
                delays.addOptionalDelay(intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.EDGE_SAMPLES, new Delay(200, () -> robot.hslides.retract(() -> {
                    delays.add(new Delay(150, this::clawGrabSample));
                })));
            }

            intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.TRANSFER);
        } else {
            if (robot.hslideLock.getCurrentState() == hSlideLockServo.LockState.DOWN) {
                transferWithoutHslides();
            } else {
                delays.addOptionalDelay(intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.EDGE_SAMPLES, new Delay(200, () -> robot.hslides.retract(() -> delays.add(new Delay(150, this::transferWithoutHslides)))));
            }

            intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.MIDDLE);
        }

        depositionArm.transfer(fineTune);
    }

    private void transferWithoutHslides() {
        delays.add(new Delay(200, robot.intake::stop));
        double delay = getTransferDelay();

        delays.add(new Delay(delay, this::clawGrabSample));
    }

    private double getTransferDelay() {
        double delay = 0;

        if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.OPEN) {
            delay = 250;
        }

        if (intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.TRANSFER && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE) {
            delay = 500;
        } else if (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.INTAKE) {
            delay = 750;
        }
        return delay;
    }

    public void clawGrabSample() {
        atSideOfSub = true;
        robot.intakeTrapdoor.open();
        robot.depoClaw.looseClose();
        Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
            gamepad_1.rumble();
            gamepad_2.rumble();
            robot.intake.setPower(0f);
        });
        clawDelay.setCancelation(300, () -> robot.intake.setPower(0f));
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
                colorSensor = false;
                if (gamepad_1 != null && gamepad_2 != null) {
                    gamepad_1.sendGamepadSignals(new RGBValue(1, 1, 1));
                    gamepad_2.sendGamepadSignals(new RGBValue(1, 1, 1));
                }

                if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.IN) {
                    delays.add(new Delay(300, () -> robot.intake.setPower(-1f)));
                }

                transfer();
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
                colorSensor = false;
                if (gamepad_1 != null && gamepad_2 != null) {
                    gamepad_1.sendGamepadSignals(new RGBValue(1, 1, 1));
                    gamepad_2.sendGamepadSignals(new RGBValue(1, 1, 1));
                }

                if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.IN) {
                    delays.add(new Delay(300, () -> robot.intake.setPower(-1f)));
                }

                transfer();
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
        if (colorSensor && robot.intake.getPower() > 0f && (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.INTAKE || intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.EDGE_SAMPLES) && robot.getAllianceColor() != RobotRevampedITD.AllianceColor.None) {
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