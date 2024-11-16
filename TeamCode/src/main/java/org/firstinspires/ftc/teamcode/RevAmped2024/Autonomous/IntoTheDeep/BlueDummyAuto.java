package org.firstinspires.ftc.teamcode.RevAmped2024.Autonomous.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;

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

    private boolean firstCycle = true;

    PathChain park;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Blue);
        follower = new Follower(hardwareMap);
        autoSelector = new SelectLinear(this);

        isRed = false;

        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);

        telemetry.update();

        Pose startingPose = new Pose(8, 45, 0);
        Pose poseOne = new Pose(53.5, 30.6);
        Pose poseTwo = new Pose(53.5, 12.8);

        follower.setStartingPose(startingPose);
        follower.setMaxPower(0.5f);

        park = follower.pathBuilder()
                .addPath(new BezierLine(new Point(startingPose), new Point(poseOne)))
                .setTangentHeadingInterpolation()
                .addPath(new BezierLine(new Point(poseOne), new Point(poseTwo)))
                .setConstantHeadingInterpolation(0)
                .build();

        waitForStart();

        while (opModeIsActive()) {
            if (firstCycle) {
                robot.hslides.retract();
                firstCycle = false;
            } else {
                follower.followPath(park);
                follower.update();

                if (!follower.isBusy()) {
                    robot.prepareForTeleOp(follower.getPose());
                }

                if (robot.hSwitch.isTouch()) {
                    robot.hslides.stop();
                    robot.hslides.resetPosition();
                    robot.hslideLock.setPositionFaster(ITDConstants.HSLIDE_LOCK_DOWN);
                }
            }
        }
    }
}