package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

public class HangMethods {
    private final RobotRevampedITD robot;
    private final DelayManager delays;

    public HangMethods(RobotRevampedITD robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
    }

    public void hangStage1() {
        robot.vslides.runToPosition(ITDConstants.VSLIDES_HANG_POS);
        delays.add(new Delay(() -> Math.abs(robot.vslides.getCurrentPosition() - ITDConstants.VSLIDES_HANG_POS) < 20, () -> {
            //robot.hang.setCurrentState(DriveTrainHangServo.DTHangState.UNLATCHED);
        }));

        robot.setCycleState(RobotRevampedITD.CycleState.HANG);
    }

    public void hangStage2() {
        //robot.hang.setCurrentState(DriveTrainHangServo.DTHangState.PULLING);
    }

    public void resetStage1() {
        //robot.hang.setCurrentState(DriveTrainHangServo.DTHangState.LATCHED);
        delays.add(new Delay(500, robot.vslides::retract));
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
    }
}
