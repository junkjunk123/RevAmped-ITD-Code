package org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.Deposition.Deposition;
import revAmped.components.ITDMechanisms.ITDRevAmpedGamepad;
import revAmped.components.ITDMechanisms.Intake.ITDColorSensor;
import revAmped.components.ITDMechanisms.Intake.Intake;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.MathUtil.MovingAverage;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

@TeleOp(name = "ITD TestBed", group = "Game")
public class ITDTeleOpTestBed extends OpMode {
    private RobotRevampedITD robot;
    private ITDRevAmpedGamepad gamepad_1;
    private ITDRevAmpedGamepad gamepad_2;
    public void init() {
        gamepad_1 = new ITDRevAmpedGamepad(gamepad1, 0.3f);
    }

    public void loop() {
        robot.drive.arcadeDrive(gamepad_1, gamepad_1.a.isToggled(), 0.5f, 0.15f, (float) Math.tan(Math.toRadians(15)), 1f);
    }
}