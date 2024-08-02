package revAmped.components.CSParts;

import com.kuriosityrobotics.shuttle.Duration;
import com.kuriosityrobotics.shuttle.HardwareTaskScope;

import java.util.concurrent.TimeoutException;

import revAmped.components.RobotRevAmpedCS;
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
            robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
        } else {
            throw new IllegalStateException("not droppable");
        }
    }

    public void dropRight() throws InterruptedException {
        if (droppable && !isAdjustModeOn) {
            robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
        } else {
            throw new IllegalStateException("not droppable");
        }
    }

    public void dropBoth() throws InterruptedException {
        if (droppable && !isAdjustModeOn) {
            robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
            robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
        } else {
            throw new IllegalStateException("not droppable");
        }
    }

    public void turnLeft() throws InterruptedException {
        if (adjustMode && !isAdjustModeOn) {
            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT);
            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void turnRight() throws InterruptedException {
        if (adjustMode && !isAdjustModeOn) {
            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_RIGHT);
            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void turnLeftExtreme() throws InterruptedException {
        if (adjustMode && !isAdjustModeOn) {
            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void turnRightExtreme() throws InterruptedException {
        if (adjustMode && !isAdjustModeOn) {
            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_RIGHT_EXTREME);
            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void adjustPixels() throws InterruptedException {
        if (adjustMode) {
            if (!isAdjustModeOn){
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_FIXED);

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
            robot.slides.runToPosition(target);
        } else {
            throw new IllegalStateException("not in adjustmode for finetune");
        }
    }

    public void twoBarDepo() throws InterruptedException {
        if (adjustMode) {
            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_MIDDLE);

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

        robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
        robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);

        robot.slides.runToInit(-30, robot.slideSwitch, false);
    }
}
