package org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.ScheduledThreadPoolExecutor;
import java.util.concurrent.TimeUnit;

import revAmped.components.CSParts.Deposition;
import revAmped.components.CSParts.Intake;
import revAmped.components.CSParts.Rest;
import revAmped.components.CSmechanisms.ShuttleTesting.ClawServo;

import revAmped.components.CSmechanisms.ShuttleTesting.TurnServo;
import revAmped.components.CSmechanisms.ShuttleTesting.TwoBarServo;
import revAmped.components.CSmechanisms.ShuttleTesting.VerticalSlideMotor;
import revAmped.components.Delays;
import revAmped.components.Gamepads;
import revAmped.components.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "CSSynchronousTeleOp", group = "Game")
public class CSSynchronousTeleOp extends OpMode {

    public static ScheduledExecutorService createScheduledExecutor() {
        ScheduledThreadPoolExecutor ses = new ScheduledThreadPoolExecutor(32,
                Executors.defaultThreadFactory());
        ses.setMaximumPoolSize(64);
        ses.setKeepAliveTime(60_000, TimeUnit.MILLISECONDS);
        return ses;
    }

    public void arcadeDrive(Gamepad gamepad1, boolean slowMode) {
        double x,y,rx;
        float DZ = 0.15f;
        double SLOW_MULT = 0.5;

        if (Math.abs(gamepad1.left_stick_y) > DZ) {
            y = -0.5*Math.tan(gamepad1.left_stick_y*1.12); // Remember, this is reversed!
        } else {
            y = 0;
        }

        if (Math.abs(gamepad1.left_stick_x) > DZ) {
            x = 0.5*Math.tan(gamepad1.left_stick_x*1.12);
        } else {
            x = 0;
        }

        if (Math.abs(gamepad1.right_stick_x) > DZ) {
            rx = 0.5*Math.tan(gamepad1.right_stick_x*1.12);
        } else {
            rx = 0;
        }

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double frontLeftPow = (y + x + rx) / denominator;
        double backLeftPow = (y - x + rx) / denominator;
        double frontRightPow = (y - x - rx) / denominator;
        double backRightPow = (y + x - rx) / denominator;

        robot.driveLeftFront.setPower(slowMode ? SLOW_MULT * frontLeftPow : frontLeftPow);
        robot.driveLeftBack.setPower(slowMode ? SLOW_MULT * backLeftPow : backLeftPow);
        robot.driveRightFront.setPower(slowMode ? SLOW_MULT * frontRightPow : frontRightPow);
        robot.driveRightBack.setPower(slowMode ? SLOW_MULT * backRightPow : backRightPow);
    }

    Gamepad gamepadPrevious1, gamepadPrevious2;
    boolean extremeDepoTurn = false;
    boolean adjustMode = false;
    Deposition deposition;
    Rest rest;
    Intake intake;
    RobotRevAmpedCS robot;

    ScheduledExecutorService ses;

    private enum CycleState {
        Intake,
        Rest,
        Depo
    }

    public static CycleState cycleState = CycleState.Intake;

    SensorThreadCS sensorThreadCS;
    LEDThreadCS ledThreadCS;

    SampleMecanumDrive drive;

    boolean slowmode;

    @Override
    public void init() {
        var ses = createScheduledExecutor();

        robot = new RobotRevAmpedCS(this);

        sensorThreadCS = new SensorThreadCS(robot);
        Thread sensor = new Thread(sensorThreadCS);

        sensor.start();

        ledThreadCS = new LEDThreadCS(robot);
        Thread LED = new Thread(ledThreadCS);

        LED.start();
        robot.setBulkReadManual();
        deposition = new Deposition(robot);
        rest = new Rest(robot);
        intake = new Intake(robot);

        drive = new SampleMecanumDrive(hardwareMap);

        gamepadPrevious1 = new Gamepad();
        gamepadPrevious2 = new Gamepad();
        Gamepads.updateGamepads(gamepadPrevious1, gamepadPrevious2, gamepad1, gamepad2);

        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
        robot.clearBulkCache();

        Gamepads.updateGamepads(gamepadPrevious1, gamepadPrevious2, gamepad1, gamepad2);

        if (gamepad1.a && !gamepadPrevious1.a) {
            slowmode = !slowmode;
        }

        if (gamepad2.dpad_down && !gamepadPrevious2.dpad_down) {
            ses.submit(() -> {deposition.vslidesGoUpAndFlipOut(CenterStageConstants.LEVELONE); return null;});
            cycleState = CycleState.Depo;
        }

        if (gamepad2.dpad_right && !gamepadPrevious2.dpad_down) {
            ses.submit(() -> {deposition.vslidesGoUpAndFlipOut(CenterStageConstants.LEVELTWO); return null;});
            cycleState = CycleState.Depo;
        }

        if (gamepad2.dpad_up && !gamepadPrevious2.dpad_down) {
            ses.submit(() -> {deposition.vslidesGoUpAndFlipOut(CenterStageConstants.LEVELFOUR); return null;});
            cycleState = CycleState.Depo;
        }

        if (gamepad2.a && !gamepadPrevious2.a && cycleState == CycleState.Depo) {
            ses.submit(() -> {deposition.dropBoth(); return null;});
        } else if (gamepad2.a && !gamepadPrevious2.a && cycleState == CycleState.Rest) {
            if (robot.depoBClaw.getPosition() == CenterStageConstants.DEPO_BCLAW_OPEN && robot.depoFClaw.getPosition() == CenterStageConstants.DEPO_FCLAW_OPEN) {
                ses.submit(() -> {rest.closeBothClaws();return null;});
            } else {
                ses.submit(() -> {rest.openBothClaws();return null;});
            }
        }

        if (gamepad2.dpad_left && cycleState == CycleState.Rest && robot.intakeTwoBar.getPosition() == CenterStageConstants.INTAKE_TWOBAR_IN) {
            ses.submit(() -> {rest.openIntakeDoor();return null;});
        }

        if (gamepad2.b && !gamepadPrevious2.b) {
            if (cycleState == CycleState.Depo) {
                ses.submit(() -> {
                    deposition.dropRight();
                    return null;
                });
            } else if (cycleState == CycleState.Rest){
                ses.submit(() -> {
                    intake.intakeOnFloor();
                    return null;
                });
                cycleState = CycleState.Intake;
            }
        }

        if (gamepad2.x && !gamepadPrevious2.x && cycleState == CycleState.Depo) {
            ses.submit(() -> {deposition.dropLeft(); return null;});
        }

        if (gamepad1.x && !gamepadPrevious1.x) {
            robot.hang.setPosition(CenterStageConstants.HANGUP);
        }

        if (gamepad1.b) {
            robot.droneLauncher.setPosition(CenterStageConstants.DRONE_LAUNCH);
        }

        if (gamepad2.y && !gamepadPrevious2.y) {

            if (cycleState == CycleState.Depo) {
                adjustMode = false;
                ses.submit(() -> {
                    deposition.vslidesCollapse();
                    return null;
                });
            } else {
                ses.submit(() -> {intake.transfer(); return null;});
            }

            cycleState = CycleState.Rest;
        }

        if (gamepad2.left_trigger > 0.1f && cycleState == CycleState.Depo) {
            ses.submit(() -> {deposition.vslidesFineTune(gamepad2.left_trigger); return null;});
        }

        if (gamepad1.right_trigger > 0.1f && cycleState == CycleState.Depo) {
            ses.submit(() -> {deposition.vslidesFineTune(-gamepad2.left_trigger); return null;});
        }

        if (gamepad1.right_trigger > 0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && !adjustMode && cycleState == CycleState.Depo) {
            ses.submit(() -> {deposition.adjustPixels(); return null;});
            adjustMode = true;
        } else if (gamepad1.right_trigger > 0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && cycleState == CycleState.Depo) {
            adjustMode = false;
            ses.submit(() -> {deposition.twoBarDepo(); return null;});
        }

        if (gamepad2.left_stick_x > 0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && !adjustMode && cycleState == CycleState.Depo) {
            if (!extremeDepoTurn) {
                ses.submit(() -> {deposition.turnRight(); return null;});
            } else {
                ses.submit(() -> {deposition.turnRightExtreme(); return null;});
            }
        } else if (gamepad2.left_stick_x < -0.2f && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && !adjustMode && cycleState == CycleState.Depo) {
            if (!extremeDepoTurn) {
                ses.submit(() -> {deposition.turnLeft(); return null;});
            } else {
                ses.submit(() -> {deposition.turnLeftExtreme(); return null;});
            }
        } else if (robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && !adjustMode && cycleState == CycleState.Depo) {
            ses.submit(() -> {deposition.twoBarDepo(); return null;});
        }

        if (gamepad2.right_stick_button && !gamepadPrevious2.right_stick_button) {
            extremeDepoTurn = !extremeDepoTurn;
        }

        if (gamepad1.dpad_up && cycleState == CycleState.Rest) {
            cycleState = CycleState.Intake;
            ses.submit(() -> {intake.intakeFromTopStack(); return null;});
        }

        if (gamepad1.dpad_right && cycleState == CycleState.Rest) {
            cycleState = CycleState.Intake;
            ses.submit(() -> {intake.intakeFromMiddleStack(); return null;});
        }

        if (gamepad1.dpad_left && cycleState == CycleState.Rest) {
            cycleState = CycleState.Rest;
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

        if (!robot.slideSwitch.isTouch()) {
            robot.slides.setPower(0);
            robot.slides.resetPosition();
        }

        if (cycleState != CycleState.Depo) {
            adjustMode = false;
        }

        if (!robot.hSwitch.isTouch()) {
            robot.hslides.setPower(0f);
            robot.hslides.resetPosition();
        }

        if (!robot.hslides.isBusy()) {
            robot.hslides.setPower(0f);
        }

        if (gamepad2.right_bumper) {
            float currentPower = robot.intake.getPower();
            ses.submit(() -> {intake.outTake(); return null;});
            Delays.waitUntil(!gamepad2.right_bumper);
            robot.intake.setPower(0f);
        }

        if (gamepad2.left_stick_button) {
            ses.submit(() -> {intake.outTake1(); return null;});
        }
    }

    public void stop() {
        for (int i = 0; i < 5; i++) {
            robot.leds[i].off();
            robot.leds[i].draw();
        }

        ses.shutdownNow();
    }
}
