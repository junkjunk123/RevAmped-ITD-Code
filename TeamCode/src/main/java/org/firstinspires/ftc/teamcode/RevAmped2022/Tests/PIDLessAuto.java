package org.firstinspires.ftc.teamcode.RevAmped2022.Tests;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.robot.Robot;

import org.apache.commons.math3.analysis.function.Add;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import revAmped.components.RobotRevAmpedCS;

@Autonomous(group = "drive")
public class PIDLessAuto extends LinearOpMode {

    public static double DISTANCE = 50;

    @Override
    public void runOpMode() throws InterruptedException {

        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);

        double y_0 = drive.getPoseEstimate().getY();

        double sum = 0;

        int n = 0;

        drive.setPIDFCoefficients(drive.getMode(drive), new PIDFCoefficients(0,0,0,0) );

        Trajectory trajectoryForward = drive.trajectoryBuilder(new Pose2d())
                .forward(DISTANCE)
                .build();

        Trajectory trajectoryBackward = drive.trajectoryBuilder(trajectoryForward.end())
                .back(DISTANCE)
                .build();

        waitForStart();

        while (opModeIsActive() && !isStopRequested() && System.currentTimeMillis() < 4000) {
            drive.followTrajectory(trajectoryForward);
            drive.followTrajectory(trajectoryBackward);

            sum = Math.abs(drive.getPoseEstimate().getY()-y_0);
            n++;
        }

        telemetry.addData("Average Error",sum/n);
    }
}