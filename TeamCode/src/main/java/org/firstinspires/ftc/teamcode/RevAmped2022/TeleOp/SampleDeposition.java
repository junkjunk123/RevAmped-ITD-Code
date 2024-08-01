package org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import revAmped.components.Delays;
import revAmped.components.Gamepads;
import revAmped.components.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

public class SampleDeposition extends OpMode {
    RobotRevAmpedCS robot;
    Gamepad gamepadPrevious1;
    Gamepad gamepadPrevious2;

    @Override
    public void init() {
        robot = new RobotRevAmpedCS(this);
        gamepadPrevious1 = new Gamepad();
        gamepadPrevious2 = new Gamepad();
    }

    public void raiseSlides(int height) {
        robot.slides.setTargetPosition(height);
        robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.slides.setPower(1);

        Delays.waitUntil(robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE);

        robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
        robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_MIDDLE);
    }

    @Override
    public void loop() {
        Gamepads.updateGamepads(gamepadPrevious1, gamepadPrevious2, gamepad1, gamepad2);

        if (gamepad2.dpad_up && !gamepadPrevious2.dpad_up) {
            raiseSlides(CenterStageConstants.LEVELFOUR);
        }

        if (gamepad2.a && !gamepadPrevious2.a) {
            robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
            robot.depoBClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
        }
    }
}
