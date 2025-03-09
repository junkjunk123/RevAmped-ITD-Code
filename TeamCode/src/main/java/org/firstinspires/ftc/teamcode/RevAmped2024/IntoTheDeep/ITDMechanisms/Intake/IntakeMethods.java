package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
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
                    robot.intakeTrapdoor.open();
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
                    robot.intakeTrapdoor.open();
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
        double delay = getTransferDelay();

        delays.add(new Delay(delay, () -> {
            delays.add(new Delay(450, this::clawGrabSample));
            robot.intakeTrapdoor.open();
        }));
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
        robot.depoClaw.looseClose();
        Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
            gamepad_1.rumble();
            gamepad_2.rumble();
            robot.intake.setPower(0f);
        });
        clawDelay.setCanceler(300, () -> robot.intake.setPower(0f));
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
            if (robot.correctColor(sampleColor) && sampleColor != ITDColorSensor.DetectionColor.None) {
                //

                if (gamepad_1 != null && gamepad_2 != null) {
                    gamepad_1.sendGamepadSignals(new RGBValue(1, 1, 1));
                    gamepad_2.sendGamepadSignals(new RGBValue(1, 1, 1));
                }

                delays.add(new Delay(250, () -> {transfer(); delays.add(new Delay(100, () -> robot.intake.setPower(-0.5f)));}));
            } else if (robot.getAllianceColor() != RobotRevampedITD.AllianceColor.None && sampleColor != ITDColorSensor.DetectionColor.None) {
                if (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.INTAKE) {
                    robot.intakeTrapdoor.dropSample(robot.colorSensor);
                } else if (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.MIDDLE) {
                    intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.MIDDLE);
                    robot.intakeTrapdoor.spitSample(robot.intake);
                }
            }
        } else {
            if (sampleColor == robot.allianceColorToDetectionColor() && sampleColor != ITDColorSensor.DetectionColor.None) {
                //delays.add(new Delay(300, () -> robot.intake.setPower(-0.5f)));

                if (gamepad_1 != null && gamepad_2 != null) {
                    gamepad_1.sendGamepadSignals(new RGBValue(1, 1, 1));
                    gamepad_2.sendGamepadSignals(new RGBValue(1, 1, 1));
                }

                delays.add(new Delay(250, () -> {transfer(); delays.add(new Delay(100, () -> robot.intake.setPower(-0.5f)));}));
            } else if (robot.getAllianceColor() != RobotRevampedITD.AllianceColor.None && sampleColor != ITDColorSensor.DetectionColor.None) {
                if (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.INTAKE) {
                    robot.intakeTrapdoor.dropSample();
                } else if (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.MIDDLE) {
                    intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.MIDDLE);
                    robot.intakeTrapdoor.spitSample(robot.intake);
                }
            }
        }
    }

    public void update() {
        if (robot.intake.getPower() > 0f && (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.INTAKE || intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.EDGE_SAMPLES) && robot.getAllianceColor() != RobotRevampedITD.AllianceColor.None) {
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

    public void toggleAtSideOfSub() {
         atSideOfSub = !atSideOfSub;
         gamepad_1.rumble();
         gamepad_2.rumble();
    }
}