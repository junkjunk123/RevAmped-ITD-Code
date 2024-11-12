package revAmped.components.ITDMechanisms;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.Deposition.Deposition;
import revAmped.components.ITDMechanisms.Intake.ITDColorSensor;
import revAmped.components.ITDMechanisms.Intake.Intake;

public class AutonomousRobotMethods {
    private RobotRevampedITD robot;
    private DelayManager delays;
    private Intake intake;
    private Deposition depo;

    public AutonomousRobotMethods(RobotRevampedITD robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
        intake = new Intake(robot, delays);
        depo = new Deposition(robot, delays);
    }

    public void intakePresetSample() {
        intakePresetSample(ITDConstants.HSLIDES_MAX);
    }

    public void intakePresetSample(int position) {
        intake.extend(ITDConstants.HSLIDES_MAX);
        delays.add(new Delay(() -> robot.hslides.getCurrentPosition() >= ITDConstants.HSLIDES_MIN_EXTENSION, () -> {intake.goDown(); robot.colorSensor.setRunning(true);}));
    }

    private void transfer() {
        robot.colorSensor.setRunning(false);
        intake.transfer();
    }

    public void basketDepo() {
        depo.highBasketDepo();
    }

    public void collapseFromBasketDeposit() {
        depo.collapseFromBasketDeposit();
    }

    public void specimenIntake() {
        depo.specimenIntake();
    }

    public void specimenTransfer() {
        depo.specimenTransfer();
    }

    public void specimenDepo() {
        depo.specimenRungDepo(true);
    }

    public void collapseFromRungDeposit() {
        depo.collapseFromRungDeposit();
    }

    public void giveToHumanPlayer() {
        depo.giveToHumanPlayer();
    }

    public void update() {
        if (robot.intakeFlipper.getPosition() == ITDConstants.INTAKE_FLIPPER_COLLECT) {
            if (!(robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.None)) {
                transfer();
            }
        }
    }
}
