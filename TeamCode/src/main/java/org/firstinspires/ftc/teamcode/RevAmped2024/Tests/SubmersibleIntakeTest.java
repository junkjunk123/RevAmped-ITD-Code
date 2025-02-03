package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import static com.pedropathing.util.Constants.fConstants;
import static com.pedropathing.util.Constants.lConstants;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.pedropathing.pathgen.Vector;
import com.pedropathing.util.Constants;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.ITDWebcam;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.SubmersibleIntake;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

@Autonomous(name = "SubmersibleIntakeTest", group = "Test")
public class SubmersibleIntakeTest extends OpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private SubmersibleIntake intake;
    private DelayManager delays;
    private ElapsedTime overallTimer;
    private PathChain goToSample, initialMove;
    private int pathState = 0;
    private boolean firstTime = true;

    @Override
    public void init() {
        Constants.setConstants(fConstants, lConstants);
        robot = new RobotRevampedITD(this, RobotRevampedITD.OpModeType.AUTO_TEST, RobotRevampedITD.AllianceColor.Red);
        follower = new Follower(hardwareMap);
        follower.setStartingPose(new Pose(0, 0, 0));
        initialMove = follower.pathBuilder()
                .addPath(new BezierLine(new Point(0,0,1), new Point(29, 0, 1)))
                .setPathEndTimeoutConstraint(100)
                .setConstantHeadingInterpolation(0)
                .build();
        delays = new DelayManager();
        overallTimer = new ElapsedTime();
        intake = new SubmersibleIntake(delays, follower, robot);
        robot.hslides.hslideInit();
        //intake.start(ITDWebcam.DetectionTarget.RedAndYellow,true, false);
    }

    @Override
    public void start() {
        follower.followPath(initialMove, true);
    }

    @Override
    public void loop() {
        autonomousPathUpdater();

        telemetry.addData("distance",intake.getDetectionVector().getMagnitude());
        telemetry.addData("theta",intake.getNormalizedAngleDetectionVector());
        telemetry.addData("follower",follower.isBusy());
        telemetry.addData("powerlf",robot.drive.leftFront.getPower());
        telemetry.addData("powerlr",robot.drive.leftRear.getPower());
        telemetry.addData("powerrf",robot.drive.rightFront.getPower());
        telemetry.addData("powerrr",robot.drive.rightRear.getPower());
        telemetry.addData("startintakeregardless",intake.isStartIntakeRegardless());
        if (goToSample != null) {
            telemetry.addData("headingVector", follower.getHeadingVector().getMagnitude());
        }

        telemetry.update();
        robot.update();
        follower.update();
        delays.update();
    }

    private void autonomousPathUpdater() {
        switch (pathState) {
            case 0:
                if (!follower.isBusy()) {
                    pathState++;
                }

                break;
            case 1:
                if (firstTime) {
                    intake.start(ITDWebcam.DetectionTarget.RedAndYellow,true, false);
                    firstTime = false;
                }

                intake.update();

                assert robot.limelight != null;
                delays.add(new Delay(() -> robot.hslides.getPower() != 0, () -> {
                    Vector detectionVector = intake.getDetectionVector();
                    goToSample = follower.pathBuilder()
                            .addPath(new BezierLine(new Point(30,0,1),new Point(30, 0, Point.CARTESIAN)))
                            .setConstantHeadingInterpolation(-(1 + 6 * detectionVector.getTheta()) * detectionVector.getTheta())
                            .setPathEndTValueConstraint(1)
                            .setPathEndTranslationalConstraint(0)
                            .setPathEndHeadingConstraint(0)
                            .build();
                    follower.followPath(goToSample, 6, false);
                }));

                break;
        }
    }
}
