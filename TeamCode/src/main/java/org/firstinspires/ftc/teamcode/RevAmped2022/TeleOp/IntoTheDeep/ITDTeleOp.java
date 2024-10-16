package org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;

import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.IntoTheDeep.Utils.ITDConstants;

//@Photon
@TeleOp(name = "ITD TeleOp", group = "Game")
public class ITDTeleOp extends OpMode {
    RobotRevampedITD robot;
    RevAmpedGamepad gamepad_1;
    RevAmpedGamepad gamepad_2;
    DelayManager delays;

    @Override
    public void init() {
        robot = new RobotRevampedITD(this, AllianceColorInstance.getAllianceColor());
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        gamepad_2 = new RevAmpedGamepad(gamepad2);
        delays = new DelayManager();
        robot.setBulkReadManual();
        robot.teleopInit();
    }

    @Override
    public void loop() {
        robot.update();
        gamepad_1.update();
        gamepad_2.update();
        delays.update();

        robot.drive.arcadeDrive(gamepad_1, gamepad_1.a.isToggled(), ITDConstants.SLOW_MULT, 0.15);

        if (gamepad_1.start.isToggled()) {
            robot.setAllianceColor(RobotRevampedITD.AllianceColor.None);
        } else if (gamepad_1.back.isPress()) {
            AllianceColorInstance.handleAllianceColor(robot);
        }

        telemetry.addData("leftfront",robot.drive.getLeftRear().getPower());
        telemetry.addData("rightrear",robot.drive.getRightRear().getPower());
        telemetry.addData("leftrear",robot.drive.getRightFront().getPower());
        telemetry.addData("rightfront",robot.drive.getLeftFront().getPower());
        telemetry.addData("gamepad_1 x",gamepad_1.left_stick_x);
        telemetry.addData("gamepad1 x",gamepad1.left_stick_x);
    }

    public void stop() {
        AllianceColorInstance.reset();
        robot.close();
    }
}