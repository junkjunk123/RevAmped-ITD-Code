package org.firstinspires.ftc.teamcode.roadrunner.drive.opmode;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;
import org.firstinspires.ftc.teamcode.roadrunner.drive.StandardTrackingWheelLocalizer;

/**
 * This is a simple teleop routine for testing localization. Drive the robot around like a normal
 * teleop routine and make sure the robot's estimated pose matches the robot's actual pose (slight
 * errors are not out of the ordinary, especially with sudden drive motions). The goal of this
 * exercise is to ascertain whether the localizer has been configured properly (note: the pure
 * encoder localizer heading may be significantly off if the track width has not been tuned).
 */
@TeleOp(group = "drive")
@Disabled
public class LocalizationTest extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {

        SampleMecanumDrive drive = new SampleMecanumDrive(hardwareMap);
        StandardTrackingWheelLocalizer localizer = (StandardTrackingWheelLocalizer) drive.getLocalizer();

        drive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        waitForStart();

        try {
            long initRight = localizer.rightEncoder.getCurrentPosition();
            long initMiddle = localizer.frontEncoder.getCurrentPosition();
            long initLeft = localizer.leftEncoder.getCurrentPosition();

            Pose2d startPose = new Pose2d(0, 0, Math.toRadians(0));
            drive.setPoseEstimate(startPose);

            while (!isStopRequested()) {
                drive.setWeightedDrivePower(
                        new Pose2d(
                                -gamepad1.left_stick_y * 0.4,
                                -gamepad1.left_stick_x * 0.4,
                                -gamepad1.right_stick_x * 0.4
                        )
                );
                drive.update();

                Pose2d poseEstimate = drive.getPoseEstimate();

                telemetry.addData("x", poseEstimate.getX());
                telemetry.addData("y", poseEstimate.getY());
                telemetry.addData("pose heading", Math.toDegrees(poseEstimate.getHeading()));
                telemetry.addData("IMU heading ", Math.toDegrees(drive.getIMUHeading()));
                telemetry.addData("left encoder ", localizer.leftEncoder.getCurrentPosition() - initLeft);
                telemetry.addData("right encoder", localizer.rightEncoder.getCurrentPosition() - initRight);
                telemetry.addData("middle encoder", localizer.frontEncoder.getCurrentPosition() - initMiddle);
                telemetry.update();
            }
        } catch (Exception e) {
            RobotLog.vv("throw exception", e.getMessage());
            throw new RuntimeException(e);
        }
    }
}