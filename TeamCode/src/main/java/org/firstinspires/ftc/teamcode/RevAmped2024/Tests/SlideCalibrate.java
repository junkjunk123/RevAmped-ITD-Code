package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.ITDMechanisms.RobotRevampedITD;

@TeleOp(name = "SlideCalibrater", group = "Test")
public class SlideCalibrate extends OpMode {
    RobotRevampedITD robot;

    @Override
    public void init() {
        robot = new RobotRevampedITD(this);
    }

    @Override
    public void loop() {
        robot.hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_UP);
        telemetry.addData("pos",robot.hslides.getCurrentPosition());
        telemetry.addData("servopos",robot.hslideLock.getPositionFaster());
        robot.update();
        telemetry.update();
    }
}
