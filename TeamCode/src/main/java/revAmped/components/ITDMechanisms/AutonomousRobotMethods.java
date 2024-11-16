package revAmped.components.ITDMechanisms;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.Deposition.Deposition;
import revAmped.components.ITDMechanisms.Deposition.DepositionAuto;
import revAmped.components.ITDMechanisms.Intake.ITDColorSensor;
import revAmped.components.ITDMechanisms.Intake.Intake;
import revAmped.components.ITDMechanisms.Intake.IntakeAuto;

public class AutonomousRobotMethods {
    private RobotRevampedITDAuto robot;
    private DelayManager delays;
    private IntakeAuto intake;
    private DepositionAuto depo;

    public AutonomousRobotMethods(RobotRevampedITDAuto robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
        intake = new IntakeAuto(robot, delays);
        depo = new DepositionAuto(robot, delays);
    }

    public void intakePresetSample() {
        intake.fullExtend();
        intake.goDown();
        robot.colorSensor.setRunning(true);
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
