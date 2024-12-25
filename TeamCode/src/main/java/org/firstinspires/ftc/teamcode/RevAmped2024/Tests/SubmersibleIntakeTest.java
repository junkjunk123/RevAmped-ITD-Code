package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.ITDWebcam;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.SubmersibleIntake;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierPoint;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;

import java.util.Arrays;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;

@TeleOp(name = "SubmersibleIntakeTest", group = "Test")
public class SubmersibleIntakeTest extends OpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private SubmersibleIntake intake;
    private DelayManager delays;
    private ElapsedTime overallTimer;
    private ElapsedTime intakeTimer;
    private PathChain goToSample;
    private boolean firstTime = true;

    @Override
    public void init() {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red, follower);
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        overallTimer = new ElapsedTime();
        intakeTimer = new ElapsedTime();
        intake = new SubmersibleIntake(delays, follower, robot);
        follower.setStartingPose(new Pose(0, 0, 0));
        robot.hslides.hslideInit();
        intake.start(ITDWebcam.DetectionTarget.RedAndYellow,true, false);
    }

    @Override
    public void loop() {
        if (intake.update(overallTimer)) {
            telemetry.addData("state","transfer_now");
            intake.stop();
        }

        assert robot.limelight != null;
        delays.add(new Delay(() -> robot.hslides.getPower() != 0, () -> {
            Vector detectionVector = intake.getDetectionVector();
            PathChain goToSample = follower.pathBuilder()
                    .addPath(new BezierLine(new Point(0,0,1),new Point(0, 0, Point.CARTESIAN)))
                    //                   .addPath(new Path(new BezierPoint(new Point(0,0,1))))
                    .setConstantHeadingInterpolation(-1.25*detectionVector.getTheta())
                    .setPathEndTValueConstraint(1)
                    .setPathEndTranslationalConstraint(0)
                    .setPathEndHeadingConstraint(0.003)
                    .build();
            follower.followPath(goToSample, 6, false);
        }));

        telemetry.addData("distance",intake.getDetectionVector().getMagnitude());
        telemetry.addData("theta",intake.getDetectionVector().getNormalizedAngle());
        telemetry.addData("hslides",robot.hslides.getTargetPosition());
        telemetry.addData("hslidesPos",robot.hslides.getCurrentPosition());
        telemetry.addData("follower",follower.isBusy());
        telemetry.addData("turnNeeded",robot.limelight.turnNeeded(intake.getDetectionVector()));
        telemetry.addData("powerlf",robot.drive.leftFront.getPower());
        telemetry.addData("powerlr",robot.drive.leftRear.getPower());
        telemetry.addData("powerrf",robot.drive.rightFront.getPower());
        telemetry.addData("powerrr",robot.drive.rightRear.getPower());
        telemetry.addData("heading",follower.getPose().getHeading());

        telemetry.update();
        robot.update();
        follower.update();
        delays.update();
    }
}
