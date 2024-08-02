package revAmped.components.CSParts;

import com.kuriosityrobotics.shuttle.Duration;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.concurrent.TimeoutException;

import revAmped.components.Delays;
import revAmped.components.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;
import revAmped.purepursuit.util.Range;

public class Intake {
    private final RobotRevAmpedCS robot;

    public Intake(RobotRevAmpedCS robot) {
        this.robot = robot;
    }

    public void closeIntakeDoor() {
        robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
    }

    public void openIntakeDoor() {
        robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
    }

    public void intakeOnFloor() throws InterruptedException {
        closeIntakeDoor();
        robot.intakeTwoBar.setPositionSynchronously(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
        robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_DOWN);
        robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_COLLECT);
        robot.intake.setPower(1f);
    }

    public void intakeFromTopStack() {
        closeIntakeDoor();
        robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_TOP);
        robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_TOP);
        robot.intake.setPower(1f);
    }

    public void intakeFromMiddleStack() {
        closeIntakeDoor();
        robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_3AND4);
        robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_3AND4);
        robot.intake.setPower(1f);
    }

    public void extendHslidesTeleOp(int length) throws InterruptedException, TimeoutException {
        closeIntakeDoor();
        Range.clip(length, 0, CenterStageConstants.TELEOP_HSLIDES_MAX);
        robot.hslides.runToPositionWithMinTargetBlocking(length, Duration.ofSeconds(10), 400);

        if (robot.intakeTilt.getPosition() == CenterStageConstants.INTAKE_TILT_DEPO && robot.intakeTwoBar.getPosition() == CenterStageConstants.INTAKE_TWOBAR_IN) {
            intakeOnFloor();
        }
    }

    public void transfer() throws InterruptedException, TimeoutException {
        if (robot.hslides.getTargetPosition() != 0 || robot.hslides.getCurrentPosition() != 0) {
            robot.hslides.runToInitWithoutEncoder(robot.hSwitch, false);
        }
        robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_UP);
        robot.intakeTwoBar.setPositionSynchronouslyWithVoltageSensor(CenterStageConstants.INTAKE_TWOBAR_IN, robot.intakeTwoBarAnalog, CenterStageConstants.MINIMUM_INTAKE_TWOBAR_VOLTAGE, true, Duration.ofSeconds(2));
        robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_DEPO);
        openIntakeDoor();
        Thread.sleep(750);
        robot.intake.setPower(0f);
    }

    public void transferWithoutVoltageSensor() throws InterruptedException {
        robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_DEPO);
        openIntakeDoor();
        Thread.sleep(750);
        robot.intake.setPower(0f);
    }

    public void outTake() {
        robot.intake.setPower(-1f);
    }

    public void outTake1() throws InterruptedException {
        float currentPower = robot.intake.getPower();
        robot.intake.setPower(-1f);
        Thread.sleep(300);
        robot.intake.setPower(currentPower);
    }
}
