package revAmped.components.CenterStageRobot.Mechanisms.CSParts;

import com.kuriosityrobotics.shuttle.Duration;
import com.kuriosityrobotics.shuttle.HardwareTaskScope;

import java.util.concurrent.TimeoutException;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;
import revAmped.purepursuit.util.Range;

public class Deposition {
    private final RobotRevAmpedCS robot;

    private volatile boolean adjustMode = false;
    private volatile boolean droppable = false;
    public volatile boolean isAdjustModeOn = false;

    public Deposition (RobotRevAmpedCS robot) {
        this.robot = robot;
    }

    public void vslidesGoUpAndFlipOut(int height) throws InterruptedException, TimeoutException {
        if (height < CenterStageConstants.MINIMUMSLIDE) {
            height = CenterStageConstants.MINIMUMSLIDE;
        }

        if (height > CenterStageConstants.LEVELTHREE) {
            height = CenterStageConstants.LEVELTHREE;
        }

        robot.slides.runToPositionWithMinTargetBlocking(height, Duration.ofSeconds(10), CenterStageConstants.MINIMUMSLIDE);
        twoBarDepo();
        adjustMode = true;
        droppable = true;
    }

    public void dropLeft() throws InterruptedException {
        if (droppable && !isAdjustModeOn) {
            robot.depoBClaw.setPositionSynchronously(CenterStageConstants.DEPO_BCLAW_OPEN);
        } else {
            throw new IllegalStateException("not droppable");
        }
    }

    public void dropRight() throws InterruptedException {
        if (droppable && !isAdjustModeOn) {
            robot.depoFClaw.setPositionSynchronously(CenterStageConstants.DEPO_FCLAW_OPEN);
        } else {
            throw new IllegalStateException("not droppable");
        }
    }

    public void dropBoth() throws InterruptedException {
        if (droppable && !isAdjustModeOn) {
            try (var scope = HardwareTaskScope.open()){
                scope.fork(this::dropLeft);
                scope.fork(this::dropRight);

                scope.join();
            }
        } else {
            throw new IllegalStateException("not droppable");
        }
    }

    public void turnLeft() throws InterruptedException {
        if (adjustMode && !isAdjustModeOn) {
            try (var scope = HardwareTaskScope.open()){
                scope.fork(() -> robot.depoTurn.setPositionSynchronously(CenterStageConstants.DEPO_TURN_LEFT));
                scope.fork(() -> robot.twoBar.setPositionSynchronously(CenterStageConstants.TWOBAR_DEPO_TURNED));

                scope.join();
            }
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void turnRight() throws InterruptedException {
        if (adjustMode && !isAdjustModeOn) {
            try (var scope = HardwareTaskScope.open()){
                scope.fork(() -> robot.depoTurn.setPositionSynchronously(CenterStageConstants.DEPO_TURN_RIGHT));
                scope.fork(() -> robot.twoBar.setPositionSynchronously(CenterStageConstants.TWOBAR_DEPO_TURNED));

                scope.join();
            }
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void turnLeftExtreme() throws InterruptedException {
        if (adjustMode && !isAdjustModeOn) {
            try (var scope = HardwareTaskScope.open()){
                scope.fork(() -> robot.depoTurn.setPositionSynchronously(CenterStageConstants.DEPO_TURN_LEFT_EXTREME));
                scope.fork(() -> robot.twoBar.setPositionSynchronously(CenterStageConstants.TWOBAR_DEPO_TURNED));

                scope.join();
            }
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void turnRightExtreme() throws InterruptedException {
        if (adjustMode && !isAdjustModeOn) {
            try (var scope = HardwareTaskScope.open()){
                scope.fork(() -> robot.depoTurn.setPositionSynchronously(CenterStageConstants.DEPO_TURN_RIGHT_EXTREME));
                scope.fork(() -> robot.twoBar.setPositionSynchronously(CenterStageConstants.TWOBAR_DEPO_TURNED));

                scope.join();
            }
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void adjustPixels() throws InterruptedException {
        if (adjustMode) {
            if (!isAdjustModeOn){
                try (var scope = HardwareTaskScope.open()){
                    scope.fork(() -> robot.depoTurn.setPositionSynchronously(CenterStageConstants.DEPO_TURN_INIT));
                    scope.fork(() -> robot.twoBar.setPositionSynchronously(CenterStageConstants.TWOBAR_FIXED));

                    scope.join();
                }

                isAdjustModeOn = false;
                droppable = false;
            }
        } else {
            throw new IllegalStateException("not in adjustmode for pixel fixer");
        }
    }

    public void vslidesFineTune(double value) throws InterruptedException, TimeoutException {
        if (adjustMode) {
            int target = (int) (Math.round(robot.slides.getTargetPosition() + value * 20));
            target = Range.clip(target, CenterStageConstants.MINIMUMSLIDE, CenterStageConstants.LEVELTHREE);
            robot.slides.runToPositionSynchronous(target, Duration.ofSeconds(6));
        } else {
            throw new IllegalStateException("not in adjustmode for finetune");
        }
    }

    public void twoBarDepo() throws InterruptedException {
        if (adjustMode) {
            try (var scope = HardwareTaskScope.open()){
                scope.fork(() -> robot.depoTurn.setPositionSynchronously(CenterStageConstants.DEPO_TURN_MIDDLE));
                scope.fork(() -> robot.twoBar.setPositionSynchronously(CenterStageConstants.TWOBAR_DEPO));

                scope.join();
            }

            isAdjustModeOn = false;
        } else {
            throw new IllegalStateException("not in adjustmode for twobar going to depo");
        }
    }

    public void vslidesCollapse() throws InterruptedException, TimeoutException {
        int target = robot.slides.getTargetPosition() + 400;
        target = Range.clip(target, CenterStageConstants.MINIMUMSLIDE, CenterStageConstants.LEVELTHREE);
        robot.slides.runToPositionSynchronous(target, Duration.ofSeconds(5));

        adjustMode = false;
        isAdjustModeOn = false;
        droppable = false;

        try (var scope = HardwareTaskScope.open()){
            scope.fork(() -> robot.depoTurn.setPositionSynchronously(CenterStageConstants.DEPO_TURN_INIT));
            scope.fork(() -> robot.twoBar.setPositionSynchronously(CenterStageConstants.TWOBAR_IN));

            scope.join();
        }

        robot.slides.runToInitSynchronously(-30, robot.slideSwitch, false, Duration.ofSeconds(6));
    }
}
