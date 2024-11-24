package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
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
        if (!(Math.signum(robot.hslides.getPower()) == -1f && robot.hslides.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER)) {
            int finalPosition = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);
            robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
            robot.depoClaw.open();
            delays.add(new Delay(100, () -> robot.hslides.runToPosition(finalPosition, delays)));
        }
    }

    public void transfer() {
        if (robot.hslides.getCurrentState() == hSlideMotor.LockState.DOWN_SLIDES_OUT) {
            depositionArm.transfer();
        }

        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        goUp();
        delays.add(new Delay(200,() -> robot.hslides.retract(() -> delays.add(new Delay(500, this::resetHslides)))));
    }

    private void resetHslides() {
        robot.hslides.resetPosition();
        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.hslides.stop();
        depositionArm.transfer();
        robot.intake.setPower(0f);
        delays.add(new Delay(250, robot.depoClaw::looseClose));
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

    public void goUp() {
        robot.depoClaw.open();
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        robot.intake.setPower(1f);
    }

    public void checkSampleColor() {
        ITDColorSensor.DetectionColor sampleColor = robot.colorSensor.getColor();
        RobotRevampedITD.AllianceColor allianceColor = robot.getAllianceColor();

        if (((allianceColor == RobotRevampedITD.AllianceColor.Red) && (sampleColor == ITDColorSensor.DetectionColor.Blue)) ||
                ((allianceColor == RobotRevampedITD.AllianceColor.Blue) && (sampleColor == ITDColorSensor.DetectionColor.Red))) {
            robot.intakeTrapdoor.dropSample(delays);
        } else if (!(sampleColor == ITDColorSensor.DetectionColor.None) && !(allianceColor == RobotRevampedITD.AllianceColor.None)) {
            hasSample = true;
            robot.intake.setPower(-0.5f);

            if (gamepad_1 != null && gamepad_2 != null) {
                gamepad_1.sendGamepadSignals(sampleColor);
                gamepad_2.sendGamepadSignals(sampleColor);
            }

            delays.add(new Delay(500, this::transfer));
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
        robot.depoClaw.open();
        robot.hslides.stop();
        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.hslides.stop();
        depositionArm.transfer(VHFinetune);
        robot.intake.setPower(0f);
        delays.add(new Delay(500,() -> {
            robot.depoClaw.looseClose();
            gamepad_1.rumble();
            gamepad_2.rumble();
        }));
    }
}