package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.TeleOp.ITDTeleOp;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;

import revAmped.components.MathUtil.RGBValue;
import revAmped.purepursuit.util.Range;

public class IntakeMethods {
    private final RobotRevampedITD robot;
    private DelayManager delays;
    private ITDRevAmpedGamepad gamepad_1;
    private ITDRevAmpedGamepad gamepad_2;
    private boolean hasSample = false;
    private DepositionArm depositionArm;

    public IntakeMethods(RobotRevampedITD robot, DelayManager delays, ITDRevAmpedGamepad gamepad_1, ITDRevAmpedGamepad gamepad_2) {
        this.robot = robot;
        this.delays = delays;
        this.gamepad_1 = gamepad_1;
        this.gamepad_2 = gamepad_2;
        depositionArm = new DepositionArm(robot.depoClaw, robot.depoTilt, robot.depoArm, robot.depoWrist, robot.VHSlide, delays);
    }

    public IntakeMethods(RobotRevampedITD robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
    }

    public void extend(int position) {
        if (!robot.hslides.isRetracting()) {
            robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);

            if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.OPEN && (robot.depoArm.getCurrentState() == DepoArmServo.ArmState.TRANSFER || robot.depoArm.getCurrentState() == DepoArmServo.ArmState.NEUTRAL) && robot.vSwitch.isTouch()) {
                int position1 = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);
                robot.depoClaw.open();

                if (robot.hslides.getCurrentState() == hSlideMotor.LockState.DOWN) {
                    robot.hslides.setCurrentState(hSlideMotor.LockState.UP);
                    delays.add(new Delay(300, () -> {
                        robot.hslides.runToPosition(position1);
                        delays.add(new Delay(500, () -> robot.hslides.setCurrentState(hSlideMotor.LockState.DOWN_SLIDES_OUT)));
                    }));
                } else {
                    delays.add(new Delay(300, () -> robot.hslides.runToPosition(position1)));
                }
            } else {
                robot.hslides.runToPosition(position, delays);
            }
        }
    }

    public void transfer() {
        if (robot.hslides.getCurrentState() == hSlideMotor.LockState.DOWN_SLIDES_OUT) {
            depositionArm.transfer();
        }

        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.depoClaw.open();
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        delays.add(new Delay(500, () -> {
            if (robot.intake.getPower() != 0f) {
                robot.intake.setPower(0.8f);
            }
        }));
        delays.add(new Delay(200,() -> robot.hslides.retract(this::resetHslides)));
    }

    private void resetHslides() {
        delays.add(new Delay(100, () -> robot.intake.setPower(0f)));

        /*
        if (!robot.isAllianceSpecificIntakeOnly()) {

         */
            depositionArm.transfer();
            delays.add(new Delay(125, () -> {
                robot.depoClaw.looseClose();
                gamepad_1.rumble();
                gamepad_2.rumble();
            }));
        //}
    }

    public void fullExtend() {
        extend(ITDConstants.HSLIDES_MAX);
    }

    public void goDown() {
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        hasSample = false;
        robot.depoClaw.open();
        robot.intakeTrapdoor.close();
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        robot.intake.setPower(1f);
    }

    public void intakeEdgeSamples() {
        robot.depoClaw.open();
        robot.intakeTrapdoor.close();
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.EDGE_SAMPLES);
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
        if (robot.intake.getPower() > 0f && robot.intakeFlipper.getCurrentState() != IntakeFlipperServo.IntakeFlipperState.TRANSFER) {
            checkSampleColor();
        }
    }

    public void intakeDown() {
        goDown();
    }

    public void manualTransfer(float VHFinetune) {
        if (robot.hslides.getCurrentState() == hSlideMotor.LockState.DOWN) {
            robot.depoClaw.open();
            robot.hslides.stop();
            robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            robot.hslides.stop();
            robot.intake.setPower(0f);
            /*
            if (!robot.isAllianceSpecificIntakeOnly()) {
             */
                depositionArm.transfer(VHFinetune);
                delays.add(new Delay(250, () -> {
                    robot.depoClaw.looseClose();
                    gamepad_1.rumble();
                    gamepad_2.rumble();
                }));
            //}
        } else {
            transfer();
        }
    }
}