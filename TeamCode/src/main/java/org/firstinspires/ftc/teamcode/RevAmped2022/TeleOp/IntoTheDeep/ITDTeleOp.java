package org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.IntoTheDeep;

import com.outoftheboxrobotics.photoncore.Photon;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;

import revAmped.components.DelayManager;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.RevAmpedGamepad;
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
    }

    @Override
    public void loop() {
        robot.clearBulkCache();
        gamepad_1.update();
        gamepad_2.update();
        delays.update();

        robot.drive.arcadeDrive(gamepad_1, gamepad_1.a.isToggled(), ITDConstants.SLOW_MULT, 0.15);

        if (gamepad_1.start.isToggled()) {
            robot.setAllianceColor(RobotRevampedITD.AllianceColor.None);
        } else if (gamepad_1.back.isPress()) {
            if (robot.getAllianceColor() == RobotRevampedITD.AllianceColor.Blue) {
                robot.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
            } else if (robot.getAllianceColor() == RobotRevampedITD.AllianceColor.Red){
                robot.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);
            } else if (AllianceColorInstance.getAllianceColor() != RobotRevampedITD.AllianceColor.None){
                robot.setAllianceColor(AllianceColorInstance.getAllianceColor());
            } else {
                robot.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
            }
        }
    }

    public void stop() {
        AllianceColorInstance.reset();
        robot.close();
    }
}