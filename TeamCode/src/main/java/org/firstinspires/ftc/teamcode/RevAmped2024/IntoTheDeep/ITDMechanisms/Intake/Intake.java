package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import revAmped.purepursuit.util.Range;

public class Intake {
    private final RobotRevampedITD robot;
    private DelayManager delays;
    private ITDRevAmpedGamepad gamepad_1;
    private ITDRevAmpedGamepad gamepad_2;
    private boolean hasSample = false;

    public Intake(RobotRevampedITD robot, DelayManager delays, ITDRevAmpedGamepad gamepad_1, ITDRevAmpedGamepad gamepad_2) {
        this.robot = robot;
        this.delays = delays;
        this.gamepad_1 = gamepad_1;
        this.gamepad_2 = gamepad_2;
    }

    public Intake(RobotRevampedITD robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
    }

    public void extend(int position) {
        if (!(Math.signum(robot.hslides.getPower()) == -1f && robot.hslides.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER)) {
            int finalPosition = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);
            robot.intakeFlipper.setPosition(ITDConstants.INTAKE_FLIPPER_UP);
            robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_OPEN);
            delays.add(new Delay(100, () -> extendHslides(finalPosition)));
        }
    }

    private void extendHslides(int position) {
        robot.hslides.runToPosition(position, delays);
    }

    public void retract() {
        robot.hslides.retract();
        delays.add(new Delay(robot.hSwitch::isTouch, () -> delays.add(new Delay(500, this::resetHslides))));
    }

    public void transfer() {
        goUp();
        delays.add(new Delay(200,this::retract));
    }

    private void resetHslides() {
        robot.hslides.resetPosition();
        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.hslides.stop();
        robot.depoArm.setPosition(ITDConstants.DEPO_ARM_TRANSFER);
        robot.depoTilt.setPosition(ITDConstants.DEPO_TILT_TRANSFER);
        robot.VHSlide.setCurrentMGNState(VHSlides.MGNState.TRANSFER);
        robot.VHSlide.setCurrentSlideState(VHSlides.SlideState.TRANSFER);
        robot.intake.setPower(0f);
        delays.add(new Delay(250,() -> {
            robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
        }));
    }

    public void fullExtend() {
        extend(ITDConstants.HSLIDES_MAX);
    }

    public void goDown() {
        hasSample = false;
        robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_OPEN);
        robot.intakeTrapdoor.close();
        robot.intakeFlipper.setPosition(ITDConstants.INTAKE_FLIPPER_COLLECT);
        robot.intake.setPower(1f);
    }

    public void intakeEdgeSamples() {
        robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_OPEN);
        robot.intakeTrapdoor.close();
        robot.intakeFlipper.setPosition(ITDConstants.INTAKE_FLIPPER_EDGE_SAMPLES);
        robot.intake.setPower(1f);
    }

    public void goUp() {
        robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_OPEN);
        robot.intakeFlipper.setPosition(ITDConstants.INTAKE_FLIPPER_UP);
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
        if (robot.intake.getPower() > 0f && robot.intakeFlipper.getPosition() != ITDConstants.INTAKE_FLIPPER_UP) {
            checkSampleColor();
        }
    }

    public void intakeDown() {
        goDown();
    }

    public void manualTransfer(float VHFinetune) {
        robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_OPEN);
        robot.hslides.stop();
        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.hslides.stop();
        robot.depoArm.setPosition(ITDConstants.DEPO_ARM_TRANSFER);
        robot.depoTilt.setPosition(ITDConstants.DEPO_TILT_TRANSFER);
        robot.VHSlide.setCurrentSlideState(VHSlides.SlideState.TRANSFER);
        robot.VHSlide.MGNTransferFinetune(VHFinetune);
        robot.intake.setPower(0f);
        delays.add(new Delay(500,() -> {
            robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
            gamepad_1.rumble();
            gamepad_2.rumble();
        }));
    }
}