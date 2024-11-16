package org.firstinspires.ftc.teamcode.RevAmped2024.Autonomous.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;

import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.linear.util.SelectLinear;

@Autonomous(name = "BlueDummyAuto",group = "Test")
public class BlueDummyAuto extends LinearOpMode {
    private RobotRevampedITD robot;
    private Follower follower;

    private SelectLinear autoSelector;
    private boolean isRed = false;
    private String basketDeposit;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Blue);
        follower = new Follower(hardwareMap);
        autoSelector = new SelectLinear(this);

        isRed = false;

        telemetry.update();

        waitForStart();

        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);
        robot.prepareForTeleOp(follower.getPose());
    }
}