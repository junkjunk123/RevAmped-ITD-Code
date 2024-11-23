package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.RobotRevampedITDAuto;
import revAmped.purepursuit.util.Range;

public class IntakeAuto {
    private final RobotRevampedITDAuto robot;
    private DelayManager delays;
    private boolean hasSample = false;

    public IntakeAuto(RobotRevampedITDAuto robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
    }

    public void extend(int position) {
        if (!(Math.signum(robot.hslides.getPower()) == -1f && robot.hslides.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER)) {
            int finalPosition = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);
            robot.intakeFlipper.setPosition(ITDConstants.INTAKE_FLIPPER_UP);
            robot.hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_UP);
            robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_OPEN);
            delays.add(new Delay(100, () -> extendHslides(finalPosition)));
        }
    }

    private void extendHslides(int position) {
        robot.hslides.runToPosition(position);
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
        robot.hslides.stop();
        robot.depoArm.setPosition(ITDConstants.DEPO_ARM_REST);
        robot.depoTilt.setPosition(ITDConstants.DEPO_TILT_REST);
        robot.VH_MGN.setPosition(ITDConstants.VH_MGN_REST);
        robot.VHSlide.setPosition(ITDConstants.VH_SLIDE_REST);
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
        robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        robot.intakeFlipper.setPosition(ITDConstants.INTAKE_FLIPPER_COLLECT);
        robot.intake.setPower(1f);
    }

    public void intakeEdgeSamples() {
        robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_OPEN);
        robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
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

        if (sampleColor != ITDColorSensor.DetectionColor.None) {
            transfer();
            robot.intake.setPower(0f);
        }
    }

    public void update() {
        if (robot.intake.getPower() > 0f && robot.intakeFlipper.getPosition() != ITDConstants.INTAKE_FLIPPER_UP) {
            checkSampleColor();
        }

        if (robot.depoArm.getPosition() == ITDConstants.DEPO_ARM_REST && robot.hslideLock.getPosition() == ITDConstants.HSLIDE_LOCK_DOWN && hasSample) {
            transferRetrial();
        }
    }

    public void transferRetrial() {
        if (robot.clawDistanceSensor.getDistance() > ITDConstants.HAS_SAMPLE_THRESHOLD) {
            transfer();
        }
    }

    public void intakeDown() {
        goDown();
    }
}