package org.firstinspires.ftc.teamcode.roadrunner.drive.opmode;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

@Autonomous(group = "drive")
@Disabled
public class PedroBackandForth extends LinearOpMode {

    public static double DISTANCE = 50;

    private Follower follower;

    private Path forwards;

    private boolean firstTime = true;

    double sum = 0;

    int n = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);

        double x_0 = drive.getPoseEstimate().getX();

        follower = new Follower(hardwareMap);

        follower.setStartingPose(new Pose(0,0,0));

        forwards = new Path(new BezierLine(new Point(0,0, Point.CARTESIAN), new Point(DISTANCE,0, Point.CARTESIAN)));
        forwards.setConstantHeadingInterpolation(0);

        waitForStart();

        while (opModeIsActive()) {
            if (firstTime == true) {
                follower.followPath(forwards);
                firstTime = false;
            }

            while (follower.isBusy()) {
                sum = Math.abs(drive.getPoseEstimate().getX() - x_0);
                n++;
            }

            if (!follower.isBusy()) {
                if (n>0) {
                    telemetry.addData("Average Error", sum / n);
                } else {
                    telemetry.addData("Average Error","0");
                }
                telemetry.update();
                idle();
            }
        }
    }
}