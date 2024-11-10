package revAmped.components.ITDMechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.Intake.ITDColorSensor;
import revAmped.purepursuit.util.Range;

public class AutonomousRobotMethods {
    private RobotRevampedITD robot;
    private DelayManager delays;

    public AutonomousRobotMethods(RobotRevampedITD robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
    }

    public void intakePresetSample() {
        intakePresetSample(ITDConstants.HSLIDES_MAX);
    }

    public void intakePresetSample(int position) {
        int finalPosition = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
        robot.hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_UP);
        delays.add(new Delay(200,() -> robot.hslides.runToPosition(finalPosition)));
        delays.add(new Delay(() -> robot.hslides.getCurrentPosition() >= ITDConstants.HSLIDES_MIN_EXTENSION, this::goDown));
    }

    private void goDown() {
        robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_COLLECT);
        robot.intake.setPowerFaster(1f);
        robot.colorSensor.setRunning(true);
    }

    private void transfer() {
        robot.colorSensor.setRunning(false);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
        robot.intake.setPowerFaster(1f);
        delays.add(new Delay(200,this::retract));
    }

    private void retract() {
        if (!(robot.hslideLock.getPositionFaster() == ITDConstants.HSLIDE_LOCK_DOWN)) {
            robot.hslides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            robot.hslides.setPower(-1f);
            delays.add(new Delay(robot.hSwitch::isTouch, this::resetHslides));
        }
    }

    private void resetHslides() {
        robot.hslides.setPowerFaster(0f);
        robot.hslides.resetPosition();
        robot.hslideLock.setPositionFaster(ITDConstants.HSLIDE_LOCK_DOWN);
        delays.add(new Delay(500,() -> robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_COLLECT)));
        delays.add(new Delay(1000, () -> robot.intake.setPowerFaster(0f)));
    }

    public void basketDepo() {
        robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
        delays.add(new Delay(200, () -> {
            retractVHSlides();
            robot.vslides.runToPosition(ITDConstants.VSLIDE_HIGH_BASKET);
            delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_HIGH_BASKET - ITDConstants.VSLIDE_THRESHOLD_DISTANCE_FROM_BASKET, this::highBasketDepositionArmExtension));
        }));
    }

    private void retractVHSlides() {
        robot.VHStage1.setPositionFaster(ITDConstants.VHSLIDE_STAGE1_RETRACTED);
        robot.VHStage2.setPositionFaster(ITDConstants.VHSLIDE_STAGE2_RETRACTED);
    }

    private void VHSlidesInit() {
        robot.VHStage1.setPositionFaster(ITDConstants.VHSLIDE_STAGE1_REST);
        robot.VHStage2.setPositionFaster(ITDConstants.VHSLIDE_STAGE2_REST);
    }

    private void retractVSlides() {
        robot.vslides.retract();
        delays.add(new Delay(robot.vSwitch::isTouch, () -> {
            robot.vslides.stop();
            robot.vslides.resetPosition();
        }));
    }

    private void highBasketDepositionArmExtension() {
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_HIGH_BASKET);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_HIGH_BASKET);
    }

    public void collapseFromBasketDeposit() {
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_REST);
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_TILT_REST);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_WRIST_REST);
        delays.add(new Delay(() -> robot.depoArmVoltageSensor.getVoltage() >= ITDConstants.ARM_VOLTAGE_THRESHOLD_SPECIMEN_TRANSFER, () -> {
            VHSlidesInit();
            retractVSlides();
        }));
    }

    public void specimenIntake() {
        robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_INTAKE);
        retractVHSlides();
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() >= ITDConstants.VSLIDE_MIN_EXTENSION_FOR_ARM, this::specimenIntakeArmExtension));
    }

    private void specimenIntakeArmExtension() {
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_SPECIMEN_INTAKE);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_SPECIMEN_INTAKE);
    }

    public void specimenTransfer() {
        robot.vslides.runToPosition(robot.vslides.getAveragedPosition() + 25);
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_REST);
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_TILT_REST);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_WRIST_REST);
        delays.add(new Delay(() -> robot.depoArmVoltageSensor.getVoltage() >= ITDConstants.ARM_VOLTAGE_THRESHOLD_SPECIMEN_TRANSFER, () -> {
            VHSlidesInit();
            retractVSlides();
        }));
    }

    public void specimenDepo() {
        robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG);
        robot.VHStage1.setPositionFaster(ITDConstants.VHSLIDE_STAGE1_SPECIMEN_DEPO);
        robot.VHStage2.setPositionFaster(ITDConstants.VHSLIDE_STAGE2_SPECIMEN_DEPO);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() >= ITDConstants.VSLIDE_MIN_EXTENSION_FOR_ARM, this::specimenDepositArmExtension));
    }

    private void specimenDepositArmExtension() {
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_HIGH_RUNG);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_HIGH_RUNG);
    }

    public void collapseFromRungDeposit() {
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
        robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_REST);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_REST);
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_REST);
        delays.add(new Delay(() -> robot.depoArmVoltageSensor.getVoltage() <= ITDConstants.ARM_VOLTAGE_THRESHOLD_SPECIMEN_DEPO_COLLAPSE, () -> {
            VHSlidesInit();
            retractVSlides();
        }));
    }

    public void giveToHumanPlayer() {
        robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
        delays.add(new Delay(200, () -> {
            retractVHSlides();
            robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN_EXTENSION_FOR_ARM + 50);
            delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN_EXTENSION_FOR_ARM, this::dropOff));
        }));
    }

    private void dropOff() {
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_WING_DROPOFF);
        delays.add(new Delay(200,() -> robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN)));
    }

    public void grapSpecimen(){}

    public void update() {
        if (robot.intakeFlipper.getPosition() == ITDConstants.INTAKE_FLIPPER_COLLECT) {
            if (!(robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.None)) {
                transfer();
            }
        }
    }
}
