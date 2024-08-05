package revAmped.components.CenterStageRobot.Mechanisms.CSParts;

import com.kuriosityrobotics.shuttle.Duration;
import com.kuriosityrobotics.shuttle.HardwareTaskScope;

import org.apache.commons.math3.stat.interval.IntervalUtils;

import java.util.concurrent.TimeoutException;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;
import revAmped.purepursuit.util.Range;

public class Intake {
    private final RobotRevAmpedCS robot;

    public Intake(RobotRevAmpedCS robot) {
        this.robot = robot;
    }

    public void closeIntakeDoor() throws InterruptedException {
        robot.intakeDoor.setPositionSynchronously(CenterStageConstants.INTAKE_DOOR_CLOSE);
    }

    public void openIntakeDoor() throws InterruptedException {
        robot.intakeDoor.setPositionSynchronously(CenterStageConstants.INTAKE_DOOR_OPEN);
    }

    public void intakeOnFloor() throws InterruptedException {
        try (var scope = HardwareTaskScope.open()) {
            scope.fork(this::closeIntakeDoor);
            scope.fork(() -> robot.intakeTwoBar.setPositionSynchronously(CenterStageConstants.INTAKE_TWOBAR_MIDDLE));

            scope.join();
        }

        robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_DOWN);

        try (var scope = HardwareTaskScope.open()) {
            scope.fork(() -> robot.intakeTwoBar.setPositionSynchronously(CenterStageConstants.INTAKE_TWOBAR_COLLECT));
            scope.fork(() -> robot.intake.setPower(1f));

            scope.join();
        }
    }

    public void intakeFromTopStack() throws InterruptedException {
        try (var scope = HardwareTaskScope.open()){
            scope.fork(this::closeIntakeDoor);
            scope.fork(() -> robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_TOP));
            scope.fork(() -> robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_TOP));
            scope.fork(() -> robot.intake.setPower(1f));

            scope.join();
        }
    }

    public void intakeFromMiddleStack() throws InterruptedException {
        try (var scope = HardwareTaskScope.open()){
            scope.fork(this::closeIntakeDoor);
            scope.fork(() -> robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_3AND4));
            scope.fork(() -> robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_3AND4));
            scope.fork(() -> robot.intake.setPower(1f));

            scope.join();
        }
    }

    public void extendHslidesTeleOp(int length) throws InterruptedException, TimeoutException {
        try (var scope = HardwareTaskScope.open()){
            scope.fork(this::closeIntakeDoor);
            scope.fork(() -> robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_3AND4));
            scope.fork(() -> robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_3AND4));
            scope.fork(() -> robot.intake.setPower(1f));

            scope.join();
        }

        Range.clip(length, 0, CenterStageConstants.TELEOP_HSLIDES_MAX);

        if (robot.hslides.getCurrentPosition() > 400) {
            try (var scope = HardwareTaskScope.open()){
                scope.fork(this::intakeOnFloor);
                scope.fork(() -> {
                    try {
                        robot.hslides.runToPositionSynchronous(length, Duration.ofSeconds(8));
                    } catch (TimeoutException e) {
                        throw new RuntimeException(e);
                    }
                });
                scope.join();
            }
        } else {
            robot.hslides.runToPositionSynchronous(400, Duration.ofSeconds(6));
            try (var scope = HardwareTaskScope.open()){
                scope.fork(this::intakeOnFloor);
                scope.fork(() -> {
                    try {
                        robot.hslides.runToPositionSynchronous(length, Duration.ofSeconds(8));
                    } catch (TimeoutException e) {
                        throw new RuntimeException(e);
                    }
                });
                scope.join();
            }
        }
    }

    public void transfer() throws InterruptedException, TimeoutException {
        if (robot.hslides.getTargetPosition() != 0 || robot.hslides.getCurrentPosition() != 0) {
            try (var scope = HardwareTaskScope.open()) {
                scope.fork(()->robot.hslides.runToInitWithoutEncoder(robot.hSwitch, false));
                scope.fork(() -> robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_UP));
                scope.join();
            }
        } else {
            robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_UP);
        }

        robot.intakeTwoBar.setPositionSynchronouslyWithVoltageSensor(CenterStageConstants.INTAKE_TWOBAR_IN, robot.intakeTwoBarAnalog, CenterStageConstants.MINIMUM_INTAKE_TWOBAR_VOLTAGE, true, Duration.ofSeconds(2));
        robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_DEPO);
        Thread.sleep(225);
        openIntakeDoor();
        Thread.sleep(750);
        robot.intake.setPower(0f);
    }

    public void transferWithoutVoltageSensor() throws InterruptedException {
        robot.intakeTilt.setPositionSynchronously(CenterStageConstants.INTAKE_TILT_DEPO);
        Thread.sleep(225);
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
