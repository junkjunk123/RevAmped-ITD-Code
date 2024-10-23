package org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.Centerstage.SynchronousTesting;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.ScheduledThreadPoolExecutor;
import java.util.concurrent.TimeUnit;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.CenterStageRobot.Mechanisms.CSParts.Deposition;
import revAmped.components.CenterStageRobot.Mechanisms.CSParts.Intake;
import revAmped.components.CenterStageRobot.Mechanisms.CSParts.Rest;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

@Disabled
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "CSSynchronousTeleOp", group = "Game")
public class CSSynchronousTeleOp extends OpMode {

    Gamepad gamepadPrevious1, gamepadPrevious2;
    boolean extremeDepoTurn = false;
    Deposition deposition;
    Rest rest;
    Intake intake;
    RobotRevAmpedCS robot;

    ScheduledExecutorService ses;

    public CSSynchronousSensorThread sensorThreadCS;
    public CSSynchronousLEDThread ledThreadCS;

    SampleMecanumDrive drive;

    boolean resetNeeded = false;
    float currentPower;

    boolean slowmode;

    long timestamp = 0;
    Button B_2 = new Button();

    public ScheduledExecutorService createScheduledExecutor(OpMode opMode) {
        ScheduledThreadPoolExecutor ses = new ScheduledThreadPoolExecutor(32,
                Executors.defaultThreadFactory()) {
            @Override
            protected void afterExecute(Runnable r, Throwable t) {
                super.afterExecute(r, t);
                if (t != null) {
                    opMode.telemetry.addData("Exception in ses", t);
                }
            }
        };
        ses.setMaximumPoolSize(64);
        ses.setKeepAliveTime(60_000, TimeUnit.MILLISECONDS);
        return ses;
    }

    @Override
    public void init() {
        ses = createScheduledExecutor(this);

        robot = new RobotRevAmpedCS(this);

        sensorThreadCS = new CSSynchronousSensorThread(robot);
        Thread sensor = new Thread(sensorThreadCS);

        sensor.start();

        ledThreadCS = new CSSynchronousLEDThread(robot);
        Thread LED = new Thread(ledThreadCS);

        LED.start();
        robot.setBulkReadManual();
        deposition = new Deposition(robot);
        rest = new Rest(robot);
        intake = new Intake(robot);

        drive = new SampleMecanumDrive(hardwareMap);

        gamepadPrevious1 = new Gamepad();
        gamepadPrevious2 = new Gamepad();

        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
        gamepadPrevious1.copy(gamepad1);
        gamepadPrevious2.copy(gamepad2);
        timestamp = System.currentTimeMillis();

        robot.clearBulkCache();

        gamepadPrevious1.copy(gamepad1);
        gamepadPrevious2.copy(gamepad2);

        drive.arcadeDrive(gamepad1, slowmode, 0.15);

        if (gamepad1.a && !gamepadPrevious1.a) {
            slowmode = !slowmode;
        }

        if (gamepad2.dpad_down && !gamepadPrevious2.dpad_down) {
            ses.submit(() -> {deposition.vslidesGoUpAndFlipOut(CenterStageConstants.LEVELONE); return null;});
            robot.cycleState = RobotRevAmpedCS.CycleState.Depo;
        }

        if (gamepad2.dpad_right && !gamepadPrevious2.dpad_down) {
            ses.submit(() -> {deposition.vslidesGoUpAndFlipOut(CenterStageConstants.LEVELTWO); return null;});
            robot.cycleState = RobotRevAmpedCS.CycleState.Depo;
        }

        if (gamepad2.dpad_up && !gamepadPrevious2.dpad_down) {
            ses.submit(() -> {deposition.vslidesGoUpAndFlipOut(CenterStageConstants.LEVELFOUR); return null;});
            robot.cycleState = RobotRevAmpedCS.CycleState.Depo;
        }

        if (gamepad2.a && !gamepadPrevious2.a && robot.cycleState == RobotRevAmpedCS.CycleState.Depo) {
            ses.submit(() -> {deposition.dropBoth(); return null;});
        } else if (gamepad2.a && !gamepadPrevious2.a && robot.cycleState == RobotRevAmpedCS.CycleState.Rest) {
            if (robot.depoBClaw.getPosition() == CenterStageConstants.DEPO_BCLAW_OPEN && robot.depoFClaw.getPosition() == CenterStageConstants.DEPO_FCLAW_OPEN) {
                ses.submit(() -> {rest.closeBothClaws();return null;});
            } else {
                ses.submit(() -> {rest.openBothClaws();return null;});
            }
        }

        if (gamepad2.dpad_left && robot.cycleState == RobotRevAmpedCS.CycleState.Rest && robot.intakeTwoBar.getPosition() == CenterStageConstants.INTAKE_TWOBAR_IN) {
            ses.submit(() -> {rest.openIntakeDoor();return null;});
        }

        if (B_2.isClicked(gamepad2.b)) {
            if (robot.cycleState == RobotRevAmpedCS.CycleState.Depo) {
                ses.submit(() -> {
                    deposition.dropRight();
                    return null;
                });
            } else if (robot.cycleState == RobotRevAmpedCS.CycleState.Rest){
                ses.submit(() -> {
                    telemetry.addData("sent","sent");
                    telemetry.update();
                    intake.intakeOnFloor();
                    return null;
                });
                robot.cycleState = RobotRevAmpedCS.CycleState.Intake;
            }
        }

        if (gamepad2.x && !gamepadPrevious2.x && robot.cycleState == RobotRevAmpedCS.CycleState.Depo) {
            ses.submit(() -> {deposition.dropLeft(); return null;});
        }

        if (gamepad1.x && !gamepadPrevious1.x) {
            ses.submit(() -> {rest.hang(); return null;});
        }

        if (gamepad1.b && !gamepadPrevious1.b) {
            ses.submit(() -> {rest.drone(); return null;});
        }

        if (gamepad2.y && !gamepadPrevious2.y) {

            if (robot.cycleState == RobotRevAmpedCS.CycleState.Depo) {
                ses.submit(() -> {
                    deposition.vslidesCollapse();
                    return null;
                });
            } else {
                ses.submit(() -> {intake.transfer(); return null;});
            }

            robot.cycleState = RobotRevAmpedCS.CycleState.Rest;
        }

        if (gamepad2.left_trigger > 0.1f && robot.cycleState == RobotRevAmpedCS.CycleState.Depo) {
            ses.submit(() -> {deposition.vslidesFineTune(gamepad2.left_trigger); return null;});
        }

        if (gamepad1.right_trigger > 0.1f && robot.cycleState == RobotRevAmpedCS.CycleState.Depo) {
            ses.submit(() -> {deposition.vslidesFineTune(-gamepad2.left_trigger); return null;});
        }

        if (gamepad1.right_trigger > 0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && robot.cycleState == RobotRevAmpedCS.CycleState.Depo) {
            ses.submit(() -> {deposition.adjustPixels(); return null;});
        } else if (gamepad1.right_trigger > 0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && robot.cycleState == RobotRevAmpedCS.CycleState.Depo) {
            ses.submit(() -> {deposition.twoBarDepo(); return null;});
        }

        if (gamepad2.left_stick_x > 0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && robot.cycleState == RobotRevAmpedCS.CycleState.Depo) {
            if (!extremeDepoTurn) {
                ses.submit(() -> {deposition.turnRight(); return null;});
            } else {
                ses.submit(() -> {deposition.turnRightExtreme(); return null;});
            }
        } else if (gamepad2.left_stick_x < -0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && robot.cycleState == RobotRevAmpedCS.CycleState.Depo) {
            if (!extremeDepoTurn) {
                ses.submit(() -> {deposition.turnLeft(); return null;});
            } else {
                ses.submit(() -> {deposition.turnLeftExtreme(); return null;});
            }
        } else if (robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && robot.cycleState == RobotRevAmpedCS.CycleState.Depo) {
            ses.submit(() -> {deposition.twoBarDepo(); return null;});
        }

        if (gamepad2.right_stick_button && !gamepadPrevious2.right_stick_button) {
            extremeDepoTurn = !extremeDepoTurn;
        }

        if (gamepad1.dpad_up && robot.cycleState == RobotRevAmpedCS.CycleState.Rest) {
            robot.cycleState = RobotRevAmpedCS.CycleState.Intake;
            ses.submit(() -> {intake.intakeFromTopStack(); return null;});
        }

        if (gamepad1.dpad_right && robot.cycleState == RobotRevAmpedCS.CycleState.Rest) {
            robot.cycleState = RobotRevAmpedCS.CycleState.Intake;
            ses.submit(() -> {intake.intakeFromMiddleStack(); return null;});
        }

        if (gamepad1.dpad_left && robot.cycleState == RobotRevAmpedCS.CycleState.Rest) {
            robot.cycleState = RobotRevAmpedCS.CycleState.Rest;
            ses.submit(() -> {intake.transferWithoutVoltageSensor(); return null;});
        }

        if (gamepad1.left_trigger > 0.2f) {
            ses.submit(() -> {intake.extendHslidesTeleOp(CenterStageConstants.TELEOP_HSLIDES_MAX); return null;});
        } else if (gamepad1.left_bumper) {
            ses.submit(() -> {intake.extendHslidesTeleOp(CenterStageConstants.TELEOP_HSLIDES_OUT); return null;});
        }

        if (!robot.slides.isBusy()) {
            robot.slides.setPower(0f);
        }

        if (!robot.slideSwitch.isTouch() && !(robot.slides.getTargetPosition() > 0)) {
            robot.slides.setPower(0);
            robot.slides.resetPosition();
        }

        if (!robot.hSwitch.isTouch()) {
            robot.hslides.setPower(0f);
            robot.hslides.resetPosition();
        }

        if (!robot.hslides.isBusy()) {
            robot.hslides.setPower(0f);
        }

        if (gamepad2.right_bumper) {
            currentPower = robot.intake.getPower();
            ses.submit(() -> {intake.outTake(); return null;});
            resetNeeded = true;
            robot.intake.setPower(currentPower);
        } else if (resetNeeded) {
            robot.intake.setPower(currentPower);
        }

        if (gamepad2.left_stick_button) {
            ses.submit(() -> {intake.outTake1(); return null;});
        }

        telemetry.addData("CycleState",robot.cycleState);
        telemetry.update();
    }

    public void stop() {
        for (int i = 0; i < 5; i++) {
            robot.leds[i].off();
            robot.leds[i].draw();
        }

        ses.shutdownNow();
    }
}
