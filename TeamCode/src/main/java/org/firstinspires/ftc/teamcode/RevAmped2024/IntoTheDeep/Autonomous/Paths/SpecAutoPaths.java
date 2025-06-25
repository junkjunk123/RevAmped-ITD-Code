package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.util.Collections;
import java.util.List;

import revAmped.components.PedroEnhancements.PathSupplier;

public class SpecAutoPaths implements PathSupplier {
    private final Pose startPose = new Pose(6.45, 64.9, Math.toRadians(180));
    private final Pose initialSpecimenDepositPose = new Pose(32.5, 72, Math.toRadians(180));
    private final Pose firstSampleIntakePose = new Pose(26.5,45,Math.toRadians(305.5));
    private final Pose secondSampleIntakePose = new Pose(28.5,36,Math.toRadians(301.5));
    private final Pose thirdSampleIntakePose = new Pose(26.5,27,Math.toRadians(302));
    private final Pose intakeSpecPose = new Pose(15.5,40,Math.toRadians(285));
    private final Pose scoreControlPose1 = new Pose(20,41, Math.toRadians(285));
    private final Pose scoreControlPose2 = new Pose(28,64,Math.toRadians(180));
    private final Pose scorePose1 = new Pose(31,63.5,Math.toRadians(180));
    private final Pose scorePose2 = new Pose(31,63.5,Math.toRadians(180));
    private final Pose scorePose3 = new Pose(31,63.75,Math.toRadians(180));
    private final Pose scorePose4 = new Pose(31,63.5,Math.toRadians(180));
    private final Pose scorePose5 = new Pose(31,63.5,Math.toRadians(180));
    
    @Override
    public Pose getStartPose() {
        return startPose;
    }

    @Override
    public List<PathChain> buildPaths(Follower follower) {
        PathChain presetScore, firstSampleIntake, firstSpecimenDeposit, secondSampleIntake, firstSpecimenIntake, secondSpecimenIntake, secondSpecimenDeposit, thirdSpecimenIntake, thirdSpecimenDeposit, thirdSampleIntake, fourthSpecimenIntake, fourthSpecimenDeposit, firstSampleDropToHumanPlayer, secondSampleDropToHumanPlayer, thirdSampleDropToHumanPlayer, fifthSpecimenIntake, fifthSpecimenDeposit;
        presetScore = follower.pathBuilder()
                .addPath(new BezierLine(startPose, initialSpecimenDepositPose))
                .setConstantHeadingInterpolation(0)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5)
                .setPathEndTimeoutConstraint(0)
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new BezierPoint(firstSampleIntakePose))
                .setConstantHeadingInterpolation(firstSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .setZeroPowerAccelerationMultiplier(3)
                .build();
        firstSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(firstSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(235))
                .setPathEndTimeoutConstraint(0)
                .setGlobalDeceleration()
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(firstSampleIntakePose, secondSampleIntakePose))
                .setConstantHeadingInterpolation(secondSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .setZeroPowerAccelerationMultiplier(3)
                .build();
        secondSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(secondSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(230))
                .setPathEndTimeoutConstraint(0)
                .setGlobalDeceleration()
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(secondSampleIntakePose, thirdSampleIntakePose))
                .setConstantHeadingInterpolation(thirdSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .setZeroPowerAccelerationMultiplier(3)
                .build();
        thirdSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(thirdSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(200))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        firstSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierLine(thirdSampleIntakePose, new Pose(intakeSpecPose.getX() - 3, intakeSpecPose.getY())))
                .setConstantHeadingInterpolation(Math.toRadians(intakeSpecPose.getHeading()))
                .setGlobalDeceleration()
                .setPathEndTimeoutConstraint(100)
                .build();
        firstSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose1))
                .setConstantHeadingInterpolation(Math.toRadians(scorePose1.getHeading()))
                .setPathEndTimeoutConstraint(0)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5)
                .build();
        secondSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose1, scoreControlPose2, scoreControlPose1, new Pose(intakeSpecPose.getX() - 0.5, intakeSpecPose.getY(), intakeSpecPose.getHeading())))
                .setConstantHeadingInterpolation(Math.toRadians(intakeSpecPose.getHeading()))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        secondSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose2))
                .setConstantHeadingInterpolation(Math.toRadians(scorePose2.getHeading()))
                .setPathEndTimeoutConstraint(0)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5)
                .build();
        thirdSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose2, scoreControlPose2, scoreControlPose1, new Pose(intakeSpecPose.getX() + 0.5, intakeSpecPose.getY(), intakeSpecPose.getHeading())))
                .setConstantHeadingInterpolation(Math.toRadians(intakeSpecPose.getHeading()))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        thirdSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, new Pose(scorePose3.getX() + 1, scorePose3.getY())))
                .setConstantHeadingInterpolation(Math.toRadians(scorePose3.getHeading()))
                .setPathEndTimeoutConstraint(0)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5)
                .build();
        fourthSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose3, scoreControlPose2, scoreControlPose1, new Pose(intakeSpecPose.getX(), intakeSpecPose.getY() - 0.5, intakeSpecPose.getHeading())))
                .setConstantHeadingInterpolation(Math.toRadians(intakeSpecPose.getHeading()))
                .setPathEndTimeoutConstraint(100)
                .setZeroPowerAccelerationMultiplier(3)
                .build();
        fourthSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, new Pose(scorePose4.getX() + 1, scorePose4.getY())))
                .setConstantHeadingInterpolation(Math.toRadians(scorePose4.getHeading()))
                .setPathEndTimeoutConstraint(0)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5)
                .build();
        fifthSpecimenIntake = follower.pathBuilder()
                .setConstantHeadingInterpolation(Math.toRadians(intakeSpecPose.getHeading()))
                .setPathEndTimeoutConstraint(100)
                .setZeroPowerAccelerationMultiplier(3)
                .build();
        fifthSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, new Pose(scorePose5.getX() + 1, scorePose5.getY())))
                .setConstantHeadingInterpolation(Math.toRadians(scorePose5.getHeading()))
                .setPathEndTimeoutConstraint(0)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5)
                .build();
        return List.of(presetScore, firstSampleIntake, firstSpecimenDeposit, secondSampleIntake, firstSpecimenIntake, secondSpecimenIntake, secondSpecimenDeposit, thirdSpecimenIntake, thirdSpecimenDeposit, thirdSampleIntake, fourthSpecimenIntake, fourthSpecimenDeposit, firstSampleDropToHumanPlayer, secondSampleDropToHumanPlayer, thirdSampleDropToHumanPlayer, fifthSpecimenIntake, fifthSpecimenDeposit);
    }
}
