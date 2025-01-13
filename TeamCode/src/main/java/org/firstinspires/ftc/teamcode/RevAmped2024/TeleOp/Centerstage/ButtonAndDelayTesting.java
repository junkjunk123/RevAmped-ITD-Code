package org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.Centerstage;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.components.CommandScheduler.Old.DelayManagerOld;
import revAmped.components.CommandScheduler.Old.DelayOld;
import revAmped.components.CommandScheduler.Old.SlideEncoderDelay;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.config.CenterStageConstants;

@Disabled
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "ButtonAndDelayTesting", group = "Game")
public class ButtonAndDelayTesting extends OpMode {

    RobotRevAmpedCS robot;
    SampleMecanumDrive drive;
    RevAmpedGamepad gamepad_1;
    DelayManagerOld delays;

    boolean test1 = false, test2 = false, test3 = false;

    @Override
    public void init() {
        robot = new RobotRevAmpedCS(this);
        drive = new SampleMecanumDrive(hardwareMap);
        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        delays = new DelayManagerOld();
    }

    @Override
    public void loop() {
        gamepad_1.update();
        delays.update();

        if(gamepad_1.a.isPress()) {
            test1 = !test1;
        } else if (gamepad_1.a.isReleased()) {
            test3 = !test3;
        }

        test2 = gamepad_1.b.isToggled();

        if (gamepad_1.x.isPress()) {
            robot.slides.runToPosition(CenterStageConstants.LEVELTWO);
            DelayOld depo = new SlideEncoderDelay(robot.slides, CenterStageConstants.MINIMUMSLIDE, true, new Runnable() {
                @Override
                public void run() {
                    robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
                    robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_MIDDLE);
                }
            });
            delays.addDelay(depo);
        }

        telemetry.addData("a pressed",test1);
        telemetry.addData("a released",test3);
        telemetry.addData("b toggled",test2);
        telemetry.update();
    }
}
