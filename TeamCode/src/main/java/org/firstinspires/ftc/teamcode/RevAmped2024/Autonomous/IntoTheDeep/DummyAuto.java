package org.firstinspires.ftc.teamcode.RevAmped2024.Autonomous.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;

import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.linear.util.SelectLinear;

@Autonomous(name = "DummyAuto",group = "Test")
@Disabled
public class DummyAuto extends LinearOpMode {
    private RobotRevampedITD robot;
    private Follower follower;

    private SelectLinear autoSelector;
    private boolean isRed = false;
    private String basketDeposit;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red);
        follower = new Follower(hardwareMap);
        autoSelector = new SelectLinear(this);

        isRed = autoSelector.selectAlliance();

        if(isRed) {
            telemetry.addData("alliance:", "red");
        } else {
            telemetry.addData("alliance:", "blue");
        }
        telemetry.update();

        waitForStart();

        if (isRed) {
            AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        } else {
            AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);
        }

        robot.prepareForTeleOp(follower.getPose());
    }
}