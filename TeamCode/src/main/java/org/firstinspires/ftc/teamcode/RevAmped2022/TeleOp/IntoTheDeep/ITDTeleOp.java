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
    RobotRevampedITD.AllianceColor allianceColor = RobotRevampedITD.AllianceColor.None;

    @Override
    public void init() {
        allianceColor = AllianceColorInstance.getAllianceColor();
        robot = new RobotRevampedITD(this, allianceColor);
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
            allianceColor = RobotRevampedITD.AllianceColor.None;
            robot.setAllianceColor(allianceColor);
        } else if (gamepad_1.back.isPress()) {
            if (allianceColor == RobotRevampedITD.AllianceColor.Blue) {
                allianceColor = RobotRevampedITD.AllianceColor.Red;
            } else if (allianceColor == RobotRevampedITD.AllianceColor.Red){
                allianceColor = RobotRevampedITD.AllianceColor.Blue;
            } else if (AllianceColorInstance.getAllianceColor() != AllianceColorInstance.getAllianceColor()){
                allianceColor = AllianceColorInstance.getAllianceColor();
            } else {
                allianceColor = RobotRevampedITD.AllianceColor.Red;
            }
            robot.setAllianceColor(allianceColor);
        }
    }

    public void stop() {
        AllianceColorInstance.reset();
        robot.close();
    }
}