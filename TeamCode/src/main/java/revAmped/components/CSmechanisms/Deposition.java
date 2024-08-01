package revAmped.components.CSmechanisms;

import com.kuriosityrobotics.shuttle.HardwareTaskScope;

import org.checkerframework.checker.units.qual.C;

import java.util.concurrent.TimeoutException;

import revAmped.config.CenterStageConstants;
import revAmped.purepursuit.util.Range;

public class Deposition {
    private final VerticalSlideMotor motor;
    private final ClawServo.FrontClawServo servoFrontClaw;
    private final ClawServo.BackClawServo servoBackClaw;
    private final TurnServo servoTurn;
    private final TwoBarServo servoTwoBar;

    private volatile boolean adjustMode = false;
    private volatile boolean droppable = false;


    public Deposition(VerticalSlideMotor motor, ClawServo.FrontClawServo servoFrontClaw, ClawServo.BackClawServo servoBackClaw, TurnServo servoTurn, TwoBarServo servoTwoBar) {
        this.motor = motor;
        this.servoFrontClaw = servoFrontClaw;
        this.servoBackClaw = servoBackClaw;
        this.servoTurn = servoTurn;
        this.servoTwoBar = servoTwoBar;
    }

    public void vslidesGoUpAndFlipOut(double height) throws InterruptedException, TimeoutException {
        if (height < CenterStageConstants.MINIMUMSLIDE) {
            height = CenterStageConstants.MINIMUMSLIDE;
        }

        if (height > CenterStageConstants.LEVELTHREE) {
            height = CenterStageConstants.LEVELTHREE;
        }

        motor.goToPosition(height/CenterStageConstants.TICKS_PER_METER);
        servoTwoBar.goToAngle(Math.PI*CenterStageConstants.TWOBAR_DEPO);
        servoTurn.goToAngle(Math.PI*CenterStageConstants.DEPO_TURN_MIDDLE);
        adjustMode = true;
        droppable = true;
    }

    public void dropLeft() throws InterruptedException {
        if (droppable) {
            servoBackClaw.goToAngle(Math.PI*CenterStageConstants.DEPO_TURN_LEFT);
        } else {
            throw new IllegalStateException("not droppable");
        }
    }

    public void dropRight() throws InterruptedException {
        if (droppable) {
            servoFrontClaw.goToAngle(Math.PI*CenterStageConstants.DEPO_TURN_RIGHT);
        } else {
            throw new IllegalStateException("not droppable");
        }
    }

    public void dropBoth() throws InterruptedException {
        if (droppable) {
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
        if (adjustMode) {
            try (var scope = HardwareTaskScope.open()){
                scope.fork(() -> servoTurn.goToAngle(Math.PI*CenterStageConstants.DEPO_TURN_LEFT));
                scope.fork(() -> servoTwoBar.goToAngle(Math.PI*CenterStageConstants.TWOBAR_DEPO_TURNED));

                scope.join();
            }
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void turnRight() throws InterruptedException {
        if (adjustMode) {
            try (var scope = HardwareTaskScope.open()){
                scope.fork(() -> servoTurn.goToAngle(CenterStageConstants.DEPO_TURN_RIGHT));
                scope.fork(() -> servoTwoBar.goToAngle(CenterStageConstants.TWOBAR_DEPO_TURNED));

                scope.join();
            }
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void turnLeftExtreme() throws InterruptedException {
        if (adjustMode) {
            try (var scope = HardwareTaskScope.open()){
                scope.fork(() -> servoTurn.goToAngle(Math.PI*CenterStageConstants.DEPO_TURN_LEFT_EXTREME));
                scope.fork(() -> servoTwoBar.goToAngle(Math.PI*CenterStageConstants.TWOBAR_DEPO_TURNED));

                scope.join();
            }
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void turnRightExtreme() throws InterruptedException {
        if (adjustMode) {
            try (var scope = HardwareTaskScope.open()){
                scope.fork(() -> servoTurn.goToAngle(Math.PI*CenterStageConstants.DEPO_TURN_RIGHT_EXTREME));
                scope.fork(() -> servoTwoBar.goToAngle(Math.PI*CenterStageConstants.TWOBAR_DEPO_TURNED));

                scope.join();
            }
        } else {
            throw new IllegalStateException("not in adjustmode depoturn");
        }
    }

    public void adjustPixels() throws InterruptedException {
        if (adjustMode) {
            try (var scope = HardwareTaskScope.open()) {
                scope.fork(() -> servoTurn.goToAngle(Math.PI*CenterStageConstants.DEPO_TURN_INIT));
                scope.fork(() -> servoTwoBar.goToAngle(Math.PI*CenterStageConstants.TWOBAR_FIXED));

                scope.join();
            }

            droppable = false;
        } else {
            throw new IllegalStateException("not in adjustmode for pixel fixer");
        }
    }

    public void vslidesFineTune(double value) throws InterruptedException, TimeoutException {
        if (adjustMode) {
            double target = motor.getTargetPositionMeters() + value * 20 / CenterStageConstants.TICKS_PER_METER;
            target = Range.clip(target, CenterStageConstants.MINIMUMSLIDE / CenterStageConstants.TICKS_PER_METER, CenterStageConstants.LEVELTHREE / CenterStageConstants.TICKS_PER_METER);
            motor.goToPosition(target);
        } else {
            throw new IllegalStateException("not in adjustmode for finetune");
        }
    }

    public void twoBarDepo() throws InterruptedException {
        if (adjustMode) {
            try (var scope = HardwareTaskScope.open()) {
                scope.fork(() -> servoTurn.goToAngle(Math.PI*CenterStageConstants.DEPO_TURN_MIDDLE));
                scope.fork(() -> servoTwoBar.goToAngle(Math.PI*CenterStageConstants.TWOBAR_DEPO));

                scope.join();
            }
        } else {
            throw new IllegalStateException("not in adjustmode for twobar going to depo");
        }
    }

    public void vslidesCollapse() throws InterruptedException, TimeoutException {
        motor.goToPosition(motor.getPositionMeters()+400/CenterStageConstants.TICKS_PER_METER);
        adjustMode = false;
        droppable = false;

        try (var scope = HardwareTaskScope.open()) {
            scope.fork(() -> servoTurn.goToAngle(Math.PI*CenterStageConstants.DEPO_TURN_INIT));
            scope.fork(() -> servoTwoBar.goToAngle(Math.PI*CenterStageConstants.TWOBAR_IN));

            scope.join();
        }

        motor.goToPosition(-30/CenterStageConstants.TICKS_PER_METER);
    }
}
