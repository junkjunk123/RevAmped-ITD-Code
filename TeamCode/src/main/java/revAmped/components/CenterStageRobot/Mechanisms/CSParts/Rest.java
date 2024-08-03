package revAmped.components.CenterStageRobot.Mechanisms.CSParts;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

public class Rest {
    private final RobotRevAmpedCS robot;

    public Rest(RobotRevAmpedCS robot) {
        this.robot = robot;
    }

    public void closeFrontClaw() {
        robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
    }

    public void closeBackClaw() {
        robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
    }

    public void closeBothClaws() {
        closeBackClaw();
        closeFrontClaw();
    }

    public void openFrontClaw() {
        robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
    }

    public void openBackClaw() {
        robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
    }

    public void openBothClaws() {
        openBackClaw();
        openFrontClaw();
    }

    public void openIntakeDoor() {
        robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
    }
}
