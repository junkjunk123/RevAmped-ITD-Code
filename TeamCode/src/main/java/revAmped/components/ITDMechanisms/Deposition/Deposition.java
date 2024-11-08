package revAmped.components.ITDMechanisms.Deposition;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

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
    }
}
