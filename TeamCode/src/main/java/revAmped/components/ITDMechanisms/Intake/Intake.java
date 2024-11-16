package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.ITDRevAmpedGamepad;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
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
            robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
            robot.hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_UP);
            robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
            delays.add(new Delay(100, () -> extendHslides(finalPosition)));
        }
    }

    private void extendHslides(int position) {
        robot.hslides.runToPosition(position);
    }

    public void retract() {
        robot.hslideLock.setPositionFaster(ITDConstants.HSLIDE_LOCK_UP);
        robot.hslides.retract();
        delays.add(new Delay(robot.hSwitch::isTouch, () -> delays.add(new Delay(500, this::resetHslides))));
    }

    public void transfer() {
        goUp();
        delays.add(new Delay(200,this::retract));
    }

    private void resetHslides() {
        robot.hslides.resetPosition();
        robot.hslides.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.hslides.stop();
        robot.hslideLock.setPositionFaster(ITDConstants.HSLIDE_LOCK_DOWN);
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_REST);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_REST);
        robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_REST);
        robot.VHSlide.setPositionFaster(ITDConstants.VH_SLIDE_REST);
        robot.intake.setPowerFaster(0f);
        delays.add(new Delay(250,() -> {
            robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
            gamepad_1.rumble();
            gamepad_2.rumble();
        }));
    }

    public void fullExtend() {
        extend(ITDConstants.HSLIDES_MAX);
    }

    public void goDown() {
        hasSample = false;
        robot.hslideLock.setPositionFaster(ITDConstants.HSLIDE_LOCK_UP);
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
        robot.intakeTrapdoor.setPositionFaster(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_COLLECT);
        robot.intake.setPowerFaster(1f);
    }

    public void intakeEdgeSamples() {
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
        robot.intakeTrapdoor.setPositionFaster(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_EDGE_SAMPLES);
        robot.intake.setPowerFaster(1f);
    }

    public void goUp() {
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
        robot.intake.setPowerFaster(1f);
    }

    public void checkSampleColor() {
        robot.colorSensor.setRunning(true);

        ITDColorSensor.DetectionColor sampleColor = robot.colorSensor.getColor();
        RobotRevampedITD.AllianceColor allianceColor = robot.getAllianceColor();

        if (((allianceColor == RobotRevampedITD.AllianceColor.Red) && (sampleColor == ITDColorSensor.DetectionColor.Blue)) ||
                ((allianceColor == RobotRevampedITD.AllianceColor.Blue) && (sampleColor == ITDColorSensor.DetectionColor.Red))) {
            robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_OPEN);
            delays.add(new Delay(1250,() -> robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED)));
        } else if (!(sampleColor == ITDColorSensor.DetectionColor.None) && !(allianceColor == RobotRevampedITD.AllianceColor.None)) {
            hasSample = true;
            robot.intake.setPowerFaster(-0.5f);
            robot.colorSensor.setRunning(false);

            if (gamepad_1 != null && gamepad_2 != null) {
                gamepad_1.sendGamepadSignals(sampleColor);
                gamepad_2.sendGamepadSignals(sampleColor);
            }

            delays.add(new Delay(500, this::transfer));
        }
    }

    public void update() {
        if (robot.intake.getPowerFaster() > 0f && robot.intakeFlipper.getPositionFaster() != ITDConstants.INTAKE_FLIPPER_UP) {
            checkSampleColor();
            robot.colorSensor.setRunning(true);
        }

        /*
        if (robot.depoArm.getPositionFaster() == ITDConstants.DEPO_ARM_REST && robot.hslideLock.getPositionFaster() == ITDConstants.HSLIDE_LOCK_DOWN && hasSample) {
            transferRetrial();
        }

         */
    }

    /*
    public void transferRetrial() {
        if (robot.clawDistanceSensor.getDistance() > ITDConstants.HAS_SAMPLE_THRESHOLD) {
            robot.hslideLock.setPositionFaster(ITDConstants.HSLIDE_LOCK_UP);
            transfer();
        }
    }

     */

    public void intakeDown() {
        goDown();
    }

    public void manualTransfer() {
        robot.hslides.stop();
        robot.hslides.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.hslides.stop();
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_REST);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_REST);
        robot.VH_MGN.setPositionFaster(ITDConstants.VH_MGN_REST);
        robot.VHSlide.setPositionFaster(ITDConstants.VH_SLIDE_REST);
        robot.intake.setPowerFaster(0f);
        delays.add(new Delay(250,() -> {
            robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_LOOSE_CLOSED);
            gamepad_1.rumble();
            gamepad_2.rumble();
        }));
    }
}