package org.firstinspires.ftc.teamcode.roadrunner.drive.opmode;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.trajectory.Trajectory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

@Autonomous(group = "drive")
public class PIDLessAuto extends LinearOpMode {

    public static double DISTANCE = 50;

    boolean firsttime = true;

    double sum = 0;

    int n = 0;

    @Override
    public void runOpMode() throws InterruptedException {

        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);

        double x_0 = drive.getPoseEstimate().getX();

        drive.setPIDFCoefficients(drive.getMode(drive), new PIDFCoefficients(0,0,0,0) );

        Trajectory trajectoryForward = drive.trajectoryBuilder(new Pose2d())
                .forward(DISTANCE)
                .build();

        waitForStart();

        while (opModeIsActive()) {
            if (firsttime) {
                drive.followTrajectory(trajectoryForward);
                firsttime = false;
            }

            while (drive.isBusy()) {
                sum = Math.abs(drive.getPoseEstimate().getX() - x_0);
                n++;
            }

            if (!drive.isBusy()) {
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