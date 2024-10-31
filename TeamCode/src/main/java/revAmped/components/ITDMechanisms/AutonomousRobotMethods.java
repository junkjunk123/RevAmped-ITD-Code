package revAmped.components.ITDMechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.Intake.ITDColorSensor;
import revAmped.components.ITDMechanisms.Intake.Intake;
import revAmped.purepursuit.util.Range;

public class AutonomousRobotMethods {
    private RobotRevampedITD robot;
    private DelayManager delays;

    public AutonomousRobotMethods(RobotRevampedITD robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
    }

    public void intakePresetSample() {
        intakePresetSample(ITDConstants.HSLIDESMAX);
    }

    public void intakePresetSample(int position) {
        int finalPosition = Range.clip(position, 0, ITDConstants.HSLIDESMAX);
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

    public void update() {
        if (robot.intakeFlipper.getPosition() == ITDConstants.INTAKE_FLIPPER_COLLECT) {
            if (!(robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.None)) {
                transfer();
            }
        }
    }

    public void transfer() {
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
        delays.add(new Delay(500,() -> robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_INIT)));
        delays.add(new Delay(1000, () -> robot.intake.setPowerFaster(0f)));
    }

    public void grapSpecimen(){}
}
