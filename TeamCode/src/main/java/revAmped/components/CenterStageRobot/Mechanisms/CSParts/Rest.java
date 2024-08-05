package revAmped.components.CenterStageRobot.Mechanisms.CSParts;

import com.kuriosityrobotics.shuttle.HardwareTaskScope;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

public class Rest {
    private final RobotRevAmpedCS robot;

    public Rest(RobotRevAmpedCS robot) {
        this.robot = robot;
    }

    public void closeFrontClaw() throws InterruptedException {
        robot.depoFClaw.setPositionSynchronously(CenterStageConstants.DEPO_FCLAW_CLOSE);
    }

    public void closeBackClaw() throws InterruptedException {
        robot.depoBClaw.setPositionSynchronously(CenterStageConstants.DEPO_BCLAW_CLOSE);
    }

    public void closeBothClaws() throws InterruptedException {
        try (var scope = HardwareTaskScope.open()) {
            scope.fork(this::closeBackClaw);
            scope.fork(this::closeFrontClaw);
            scope.join();
        }
    }

    public void openFrontClaw() throws InterruptedException {
        robot.depoFClaw.setPositionSynchronously(CenterStageConstants.DEPO_FCLAW_OPEN);
    }

    public void openBackClaw() throws InterruptedException {
        robot.depoBClaw.setPositionSynchronously(CenterStageConstants.DEPO_BCLAW_OPEN);
    }

    public void openBothClaws() throws InterruptedException {
        try (var scope = HardwareTaskScope.open()) {
            scope.fork(this::openBackClaw);
            scope.fork(this::openFrontClaw);
            scope.join();
        }
    }

    public void openIntakeDoor() throws InterruptedException {
        robot.intakeDoor.setPositionSynchronously(CenterStageConstants.INTAKE_DOOR_OPEN);
    }

    public void hang() throws InterruptedException {
        robot.hang.setPosition(CenterStageConstants.HANGUP);
    }

    public void drone() throws InterruptedException {
        robot.droneLauncher.setPosition(CenterStageConstants.DRONE_LAUNCH);
    }
}
