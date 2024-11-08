package revAmped.components.ITDMechanisms.Deposition;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.RobotRevampedITD;

public class Deposition {
    private final DelayManager delays;
    private final RobotRevampedITD robot;

    public Deposition(DelayManager delays, RobotRevampedITD robot) {
        this.delays = delays;
        this.robot = robot;
    }

    public void highBasketDepo() {
        robot.depoClaw.setPosition(ITDConstants.DEPO_CLAW_CLOSED);
        delays.add(new Delay(200, () -> {
            retractVHSlides();
            robot.vslides.runToPosition(ITDConstants.VSLIDE_HIGH_BASKET);
            delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_HIGH_BASKET, this::basketDepositionHigh));
        }));
    }

    public void retractVHSlides() {
        robot.VHStage1.setPositionFaster(ITDConstants.VHSLIDE_STAGE1_RETRACTED);
        robot.VHStage2.setPositionFaster(ITDConstants.VHSLIDE_STAGE2_RETRACTED);
    }

    public void retractVSlides() {
        robot.vslides.retract();
        delays.add(new Delay(robot.vSwitch::isTouch, () -> {
            robot.vslides.setPower(0f);
        }));
    }

    private void basketDepositionHigh() {
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_HIGH_BASKET_DEPOSIT);
        robot.depoTilt.setPositionFaster(ITDConstants.DEPO_TILT_HIGH_BASKET);
    }

    public void closeClaw() {
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_CLOSED);
    }

    public void openClaw() {
        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
    }

    public void specimenTransfer() {
        robot.depoArm.setPositionFaster(ITDConstants.DEPO_ARM_REST);
        delays.add(new Delay(() -> robot.depoArmVoltageSensor.getVoltage() >= ITDConstants.MIN_ARM_VOLTAGE_THRESHOLD_SPECIMEN_TRANSFER, () -> {
            retractVHSlides();
            retractVSlides();
        }));
    }
}
