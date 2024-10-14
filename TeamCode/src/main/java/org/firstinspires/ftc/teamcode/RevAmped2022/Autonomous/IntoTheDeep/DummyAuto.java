package org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous.IntoTheDeep.Utils.AutoUpdater;
import org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;

import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.linear.util.SelectLinear;

@Autonomous(name = "DummyAuto",group = "Test")
public class DummyAuto extends LinearOpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private AutoUpdater updater;

    private SelectLinear autoSelector;
    private boolean isRed = false;
    private String basketDeposit;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    private AutoUpdater.AutoState state = AutoUpdater.AutoState.SPECIMEN_SCORE;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red);
        follower = new Follower(hardwareMap);
        autoSelector = new SelectLinear(this);

        isRed = autoSelector.selectAlliance();

        updater = new AutoUpdater(robot, follower, true, true, basketDeposit);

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