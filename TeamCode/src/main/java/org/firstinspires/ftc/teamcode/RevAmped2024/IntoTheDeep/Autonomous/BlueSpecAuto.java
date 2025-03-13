package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.CommandScheduler.Scheduler;
import revAmped.util.Range;

@Config
@Autonomous(name = "BlueSpecAuto", group = "Game")
public class BlueSpecAuto extends OpMode {
    private Scheduler scheduler;
    private RobotRevampedITD robot;
    private Follower follower;
    private final ElapsedTime intakeTimer = new ElapsedTime();
    private int pathState = 0;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = false;
    private boolean autisticSampleScore = false;
    private final Pose startPose = pose(6.45, 66, 0);
    private final Pose initialSpecimenDepositPose = pose(30, 72, Math.toRadians(300));
    private final Pose firstSampleIntakePose = pose(0,0,Math.toRadians(315));
    private final Pose secondSampleIntakePose = pose(0,0,Math.toRadians(315));
    private final Pose thirdSampleIntakePose = pose(0,0,Math.toRadians(315));
    private final Pose intakeSpecPose = pose(6.25,78.25,Math.toRadians(45));
    private final Pose scoreControlPose1 = pose(20,41, Math.toRadians(45));
    private final Pose scoreControlPose2 = pose(28,64,Math.toRadians(45));
    private final Pose scorePose1 = pose(36.5,60,Math.toRadians(45));
    private final Pose scorePose2 = pose(36.5,62,Math.toRadians(45));
    private final Pose scorePose3 = pose(36.5,64,Math.toRadians(45));
    private final Pose scorePose4 = pose(36.5,66,Math.toRadians(45));
    private final Pose scorePose5 = pose(36.5,68,Math.toRadians(45));
    private final Pose scoreSampleAutisticPose = pose(26,131,Math.toRadians(0)); //Tangential
    private final Pose scoreSamplePose = pose(10,128.5,Math.toRadians(270));
    private PathChain presetScore, firstSampleIntake, firstSpecimenDeposit, secondSampleIntake, firstSpecimenIntake, secondSpecimenIntake, secondSpecimenDeposit, thirdSpecimenIntake, thirdSpecimenDeposit, thirdSampleIntake, fourthSpecimenIntake, fourthSpecimenDeposit, intakeSample, scoreSample, firstSampleDropToHumanPlayer, secondSampleDropToHumanPlayer, thirdSampleDropToHumanPlayer;

    public Pose pose(double x, double y, double heading) {
        Pose temp = new Pose(x, y, heading);
        return MathFunctions.subtractPoses(temp, startPose);
    }

    public Pose convertBack(Pose pose) {
        return MathFunctions.addPoses(pose, startPose);
    }

    @Override
    public void init() {

    }

    @Override
    public void loop() {

    }

    private void buildPaths() {
        presetScore = follower.pathBuilder()
                .addPath(new BezierLine(new Pose(), initialSpecimenDepositPose))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .addPath(new BezierPoint(initialSpecimenDepositPose))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(initialSpecimenDepositPose, firstSampleIntakePose))
                .setConstantHeadingInterpolation(firstSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        firstSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(firstSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(225))
                .setPathEndTimeoutConstraint(0)
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(firstSampleIntakePose, secondSampleIntakePose))
                .setConstantHeadingInterpolation(secondSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        secondSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(secondSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(225))
                .setPathEndTimeoutConstraint(0)
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(secondSampleIntakePose, thirdSampleIntakePose))
                .setConstantHeadingInterpolation(thirdSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        thirdSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(thirdSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(225))
                .setPathEndTimeoutConstraint(100)
                .build();
        firstSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierLine(thirdSampleIntakePose, intakeSpecPose))
                .setLinearHeadingInterpolation(Math.toRadians(225), Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();
        firstSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose1))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(0)
                .build();
        secondSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose1, scoreControlPose2, scoreControlPose1, intakeSpecPose))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();
        secondSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose2))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(0)
                .build();
        thirdSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose2, scoreControlPose2, scoreControlPose1, intakeSpecPose))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();
        thirdSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose3))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(0)
                .build();
        fourthSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose3, scoreControlPose2, scoreControlPose1, intakeSpecPose))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();
        fourthSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose4))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();
        intakeSample = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose4, scoreControlPose2, scoreControlPose1, intakeSpecPose))
                .setConstantHeadingInterpolation(Math.toRadians(45))
                .setPathEndTimeoutConstraint(100)
                .build();

        if (autisticSampleScore) {
            scoreSample = follower.pathBuilder()
                    .addPath(new BezierLine(intakeSpecPose, scoreSampleAutisticPose))
                    .setTangentHeadingInterpolation()
                    .setPathEndTimeoutConstraint(100)
                    .build();
        } else {
            scoreSample = follower.pathBuilder()
                    .addPath(new BezierLine(intakeSpecPose, scoreSampleAutisticPose))
                    .setTangentHeadingInterpolation()
                    .setPathEndTimeoutConstraint(100)
                    .build();
        }
    }
}
