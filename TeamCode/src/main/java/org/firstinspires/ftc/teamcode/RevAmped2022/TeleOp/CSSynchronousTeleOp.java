package org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.ScheduledThreadPoolExecutor;
import java.util.concurrent.TimeUnit;
import revAmped.components.CSmechanisms.*;
import revAmped.components.Gamepads;
import revAmped.components.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "CSSynchronousTeleOp", group = "Game")
public class CSSynchronousTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        var ses = createScheduledExecutor();
        RobotRevAmpedCS robot;

        try {
            robot = new RobotRevAmpedCS(this);
            Deposition deposition = new Deposition(new VerticalSlideMotor(robot.slides, robot.slideSwitch), new ClawServo.FrontClawServo(robot.depoFClaw.getServo()), new ClawServo.BackClawServo(robot.depoBClaw.getServo()), new TurnServo(robot.depoTurn.getServo()), new TwoBarServo(robot.twoBar.getServo()));
            Gamepad gamepadPrevious1 = new Gamepad();
            Gamepad gamepadPrevious2 = new Gamepad();
            Gamepads.updateGamepads(gamepadPrevious1, gamepadPrevious2, gamepad1, gamepad2);
            boolean adjustMode = false;
            boolean extremeDepoTurn = false;

            waitForStart();

            while (opModeIsActive()) {
                Gamepads.updateGamepads(gamepadPrevious1, gamepadPrevious2, gamepad1, gamepad2);

                if (gamepad2.dpad_down && !gamepadPrevious2.dpad_down) {
                    ses.submit(() -> {deposition.vslidesGoUpAndFlipOut(CenterStageConstants.LEVELONE); return null;});
                }

                if (gamepad2.dpad_right && !gamepadPrevious2.dpad_down) {
                    ses.submit(() -> {deposition.vslidesGoUpAndFlipOut(CenterStageConstants.LEVELTWO); return null;});
                }

                if (gamepad2.dpad_up && !gamepadPrevious2.dpad_down) {
                    ses.submit(() -> {deposition.vslidesGoUpAndFlipOut(CenterStageConstants.LEVELFOUR); return null;});
                }

                if (gamepad2.a && !gamepadPrevious2.a) {
                    ses.submit(() -> {deposition.dropBoth(); return null;});
                }

                if (gamepad2.b && !gamepadPrevious2.b && robot.slideSwitch.isTouch()) {
                    ses.submit(() -> {deposition.dropRight(); return null;});
                }

                if (gamepad2.x && !gamepadPrevious2.x && robot.slideSwitch.isTouch()) {
                    ses.submit(() -> {deposition.dropLeft(); return null;});
                }

                if (gamepad2.y && !gamepadPrevious2.y && robot.slideSwitch.isTouch()) {
                    adjustMode = false;
                    ses.submit(() -> {deposition.vslidesCollapse(); return null;});
                }

                if (gamepad2.left_trigger > 0.1f) {
                    ses.submit(() -> {deposition.vslidesFineTune(gamepad2.left_trigger); return null;});
                }

                if (gamepad1.right_trigger > 0.1f) {
                    ses.submit(() -> {deposition.vslidesFineTune(-gamepad2.left_trigger); return null;});
                }

                if (gamepad1.right_trigger > 0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && !adjustMode) {
                    ses.submit(() -> {deposition.adjustPixels(); return null;});
                    adjustMode = true;
                } else if (gamepad1.right_trigger > 0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE) {
                    adjustMode = false;
                    ses.submit(() -> {deposition.twoBarDepo(); return null;});
                }

                if (gamepad2.left_stick_x > 0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && !adjustMode) {
                    if (!extremeDepoTurn) {
                        ses.submit(() -> {deposition.turnRight(); return null;});
                    } else {
                        ses.submit(() -> {deposition.turnRightExtreme(); return null;});
                    }
                } else if (gamepad2.left_stick_x < -0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && !adjustMode) {
                    if (!extremeDepoTurn) {
                        ses.submit(() -> {deposition.turnLeft(); return null;});
                    } else {
                        ses.submit(() -> {deposition.turnLeftExtreme(); return null;});
                    }
                } else if (robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && !adjustMode) {
                    ses.submit(() -> {deposition.twoBarDepo(); return null;});
                }

                if (gamepad2.right_stick_button && !gamepadPrevious2.right_stick_button) {
                    extremeDepoTurn = !extremeDepoTurn;
                }
            }
        } finally {
            ses.shutdownNow();
        }
    }

    public static ScheduledExecutorService createScheduledExecutor() {
        ScheduledThreadPoolExecutor ses = new ScheduledThreadPoolExecutor(32,
                Executors.defaultThreadFactory());
        ses.setMaximumPoolSize(64);
        ses.setKeepAliveTime(60_000, TimeUnit.MILLISECONDS);
        return ses;
    }
}
