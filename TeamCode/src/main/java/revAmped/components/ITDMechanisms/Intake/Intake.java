package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.ITDRevAmpedGamepad;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.purepursuit.util.Range;

public class Intake {
    private final RobotRevampedITD robot;
    //private DelayManagerOld delays;
    private DelayManager delays;
    public volatile int hslidePosition; //ERM ACTUALLY DONT CHANGE IN TELEOP FILE
    private ITDRevAmpedGamepad gamepad_1;
    private ITDRevAmpedGamepad gamepad_2;

    public Intake(RobotRevampedITD robot, DelayManager delays, ITDRevAmpedGamepad gamepad_1, ITDRevAmpedGamepad gamepad_2) { //DelayManagerOld delays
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
        if (!(Math.signum(robot.hslides.getPowerFaster()) == -1f && robot.hslides.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER)) {
            int finalPosition = Range.clip(position, 0, ITDConstants.HSLIDES_MAX);
            robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
            robot.hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_UP);
            //delays.addDelay(new TimeDelay(100, () -> extension(finalPosition)));
            delays.add(new Delay(100, () -> extension(finalPosition)));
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
            delays.add(new Delay(robot.hSwitch::isTouch, this::resetHslides));
        }
    }

    public void transfer() {
        goUp();
        //delays.addDelay(new TimeDelay(200,this::retract));
        delays.add(new Delay(200,this::retract));
    }

    private void resetHslides() {
        robot.hslides.setPowerFaster(0f);
        robot.hslides.resetPosition();
        robot.hslideLock.setPositionFaster(ITDConstants.HSLIDE_LOCK_DOWN);
        //delays.addDelay(new TimeDelay(1000,() -> robot.hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_DOWN)));
        //delays.addDelay(new TimeDelay(2000, () -> robot.intake.setPowerFaster(0f)));
        delays.add(new Delay(1000, () -> robot.intake.setPowerFaster(0f)));
        delays.add(new Delay(1500,() -> robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_LOOSE_CLOSED)));
        hslidePosition = 0;
    }

    public void fullExtend() {
        extend(ITDConstants.HSLIDES_MAX);
        robot.intake.setPower(1f);
    }

    public void goDown() {
        robot.intakeTrapdoor.setPositionFaster(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_COLLECT);
        robot.intake.setPowerFaster(1f);
    }

    public void intakeEdgeSamples() {
        robot.intakeTrapdoor.setPositionFaster(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_EDGE_SAMPLES);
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
            delays.add(new Delay(500,() -> robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED)));
        } else if (!(sampleColor == ITDColorSensor.DetectionColor.None)) {
            outtake(0.5f);
            robot.colorSensor.setRunning(false);

            if (gamepad_1 != null && gamepad_2 != null) {
                gamepad_1.sendGamepadSignalsSampleDetection(sampleColor != ITDColorSensor.DetectionColor.Yellow);
                gamepad_2.sendGamepadSignalsSampleDetection(sampleColor != ITDColorSensor.DetectionColor.Yellow);
            }

            delays.add(new Delay(500, this::transfer));
        }
    }

    public void update() {
        if (robot.intake.isRunning() && robot.intakeFlipper.getPositionFaster() != ITDConstants.INTAKE_FLIPPER_UP) {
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
        if (robot.intakeTrapdoor.getPositionFaster() == ITDConstants.INTAKE_TRAPDOOR_OPEN) {
            robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        } else if (robot.intakeTrapdoor.getPositionFaster() == ITDConstants.INTAKE_TRAPDOOR_CLOSED){
            robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_OPEN);
        }
    }
}