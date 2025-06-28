package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

@Disabled
@TeleOp(name = "RUN_TS_FOR_LIMELIGHT", group = "Test")
public class AllisonRunTSForLimelight extends LinearOpMode {
    private RobotRevampedITD robot;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITD(this);
        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.MIDDLE, ITDConstants.INTAKE_ARM_LIMELIGHT_DETECTION);
        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.MIDDLE, ITDConstants.INTAKE_TILT_LIMELIGHT_DETECTION);

        waitForStart();
        idle();
    }
}
