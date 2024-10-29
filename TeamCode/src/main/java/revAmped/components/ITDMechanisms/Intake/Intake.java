package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import java.util.ConcurrentModificationException;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.Delay2;
import revAmped.components.Delays.DelayManager;
import revAmped.components.Delays.DelayManager2;
import revAmped.components.Delays.LimitSwitchDelay;
import revAmped.components.Delays.TimeDelay;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.ITDMechanisms.ITDRevAmpedGamepad;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.purepursuit.util.Range;

public class Intake {
    private final RobotRevampedITD robot;
    //private DelayManager delays;
    private DelayManager2 delays;
    public volatile int hslidePosition; //ERM ACTUALLY DONT CHANGE IN TELEOP FILE
    private ITDRevAmpedGamepad gamepad_1;
    private ITDRevAmpedGamepad gamepad_2;

    public Intake(RobotRevampedITD robot, DelayManager2 delays, ITDRevAmpedGamepad gamepad_1, ITDRevAmpedGamepad gamepad_2) { //DelayManager delays
        this.robot = robot;
        this.delays = delays;
        this.gamepad_1 = gamepad_1;
        this.gamepad_2 = gamepad_2;
    }

    public void extend(int position) {
        if (!(Math.signum(robot.hslides.getPowerFaster()) == -1f && robot.hslides.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER)) {
            int finalPosition = Range.clip(position, 0, ITDConstants.HSLIDESMAX);
            robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
            robot.hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_UP);
            //delays.addDelay(new TimeDelay(100, () -> extension(finalPosition)));
            delays.add(new Delay2(100, () -> extension(finalPosition)));
        }
    }

    private void extension(int position) {
        extendHslides(position);
    }

    private void extendHslides(int position) {
        robot.hslides.runToPosition(position);
        hslidePosition = position;
    }

    public void retract() {
        if (!(robot.hslideLock.getPositionFaster() == ITDConstants.HSLIDE_LOCK_DOWN)) {
            robot.hslides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            robot.hslides.setPower(-1f);
            //delays.addDelay(new LimitSwitchDelay(robot.hSwitch, true, this::resetHslides, false));
            delays.add(new Delay2(robot.hSwitch::isTouch, this::resetHslides));
        }
    }

    public void transfer() {
        goUp();
        //delays.addDelay(new TimeDelay(200,this::retract));
        delays.add(new Delay2(200,this::retract));
    }

    private void resetHslides() {
        robot.hslides.setPowerFaster(0f);
        robot.hslides.resetPosition();
        robot.hslideLock.setPositionFaster(ITDConstants.HSLIDE_LOCK_DOWN);
        //delays.addDelay(new TimeDelay(1000,() -> robot.hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_DOWN)));
        //delays.addDelay(new TimeDelay(2000, () -> robot.intake.setPowerFaster(0f)));
        delays.add(new Delay2(1000,() -> robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_INIT)));
        delays.add(new Delay2(2000, () -> robot.intake.setPowerFaster(0f)));
        hslidePosition = 0;

    }

    public void fullExtend() {
        extend(ITDConstants.HSLIDESMAX);
    }

    public void goDown() {
        robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_COLLECT);
        robot.intake.setPowerFaster(1f);
    }

    public void slightExtension() {
        extend(ITDConstants.HSLIDES_MIN_EXTENSION);
    }

    public void goUp() {
        robot.colorSensor.setRunning(false);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
        robot.intake.setPowerFaster(1f);
    }

    public void outtake() {
        robot.intake.setPowerFaster(-1f);
    }

    public void outtake(float power) {
        if (Math.signum(power) != -1f) {
            power = - power;
        }

        robot.intake.setPowerFaster(power);
    }

    public void checkSampleColor() {
        ITDColorSensor.DetectionColor sampleColor;
        RobotRevampedITD.AllianceColor allianceColor;

        sampleColor = robot.colorSensor.getColor();
        allianceColor = robot.getAllianceColor();

        if (((allianceColor == RobotRevampedITD.AllianceColor.Red) && (sampleColor == ITDColorSensor.DetectionColor.Blue)) ||
                ((allianceColor == RobotRevampedITD.AllianceColor.Blue) && (sampleColor == ITDColorSensor.DetectionColor.Red))) {
            robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_OPEN);
            //delays.addDelay(new TimeDelay(500, () -> robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED)));
            delays.add(new Delay2(500,() -> robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED)));
        } else if (!(sampleColor == ITDColorSensor.DetectionColor.None)) {
            outtake(0.5f);
            robot.colorSensor.setRunning(false);
            gamepad_1.sendGamepadSignalsSampleDetection(sampleColor != ITDColorSensor.DetectionColor.Yellow);
            gamepad_2.sendGamepadSignalsSampleDetection(sampleColor != ITDColorSensor.DetectionColor.Yellow);
            delays.add(new Delay2(500, this::transfer));
        }
    }

    public void update() {
        if (robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_COLLECT) {
            robot.colorSensor.setRunning(true);
            checkSampleColor();
        }
    }

    public void outtakeToggle() {
        if (robot.intake.getPowerFaster() == 0f) {
            outtake(0.5f);
        } else {
            robot.intake.setPower(0f);
        }
    }

    public void intakeDown() {
        if (!(robot.hslideLock.getPositionFaster() == ITDConstants.HSLIDE_LOCK_DOWN)){
            goDown();
        } else {
            slightExtension();
        }
    }

    public void intakeToggle() {
        if (robot.intake.getPowerFaster() == 0f) {
            robot.intake.setPowerFaster(1f);
        } else {
            robot.intake.setPower(0f);
        }
    }

    public void trapdoorToggle() {
        robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        if (robot.intakeTrapdoor.getPositionFaster() == ITDConstants.INTAKE_TRAPDOOR_OPEN) {
            robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        } else {
            robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_OPEN);
        }
    }
}