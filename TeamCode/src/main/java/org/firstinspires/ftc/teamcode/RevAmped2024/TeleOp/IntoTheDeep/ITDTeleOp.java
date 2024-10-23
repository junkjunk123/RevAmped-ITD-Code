package org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;

import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

@TeleOp(name = "ITD TeleOp", group = "Game")
public class ITDTeleOp extends OpMode {
    private RobotRevampedITD robot;
    private RevAmpedGamepad gamepad_1;
    private RevAmpedGamepad gamepad_2;
    private DelayManager delays;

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
        //Update Functions - Called Once at Start of Every Loop
        robot.update();
        gamepad_1.update();
        gamepad_2.update();
        delays.update();

        // Arcade Drive
        // The last two constants can be tuned to driver's preference.
        // The 3rd parameter changes the minimum the joystick should move in order to count.
        // The 4th parameter changes the angle between the joysticks to create better strafing and combat unwanted strafing.
        robot.drive.arcadeDrive(gamepad_1, gamepad_1.a.isToggled(), ITDConstants.SLOW_MULT, 0.15, Math.tan(Math.toRadians(15)));

        //Change alliance colors (for intake)
        if (gamepad_1.start.isToggled()) {robot.setAllianceColor(RobotRevampedITD.AllianceColor.None);}
        else if (gamepad_1.back.isPress()) {AllianceColorInstance.handleAllianceColor(robot);}
    }

    public void stop() {
        AllianceColorInstance.reset();
        robot.close();
    }
}