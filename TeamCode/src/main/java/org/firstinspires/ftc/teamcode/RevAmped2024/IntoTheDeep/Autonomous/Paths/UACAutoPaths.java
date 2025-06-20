package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.Paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;

import org.opencv.core.Mat;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import revAmped.components.PedroEnhancements.PathSupplier;

public class UACAutoPaths implements PathSupplier {
    Pose startPose = new Pose(8.8, 118.7, Math.toRadians(315));
    Pose firstSampleIntake = new Pose(17.25,129.5, Math.toRadians(-15.5));
    Pose secondSampleIntake = new Pose(20, 133.5, Math.toRadians(-7));
    Pose thirdSampleIntake = new Pose(20, 135.5, Math.toRadians(13));
    Pose HPDepo = new Pose(10, 123, Math.toRadians(270));
    Pose HPIntake = new Pose(10, 55, Math.toRadians(270));

    @Override
    public Pose getStartPose() {
        return startPose;
    }

    public List<PathChain> buildPaths(Follower follower) {
        PathChain scorePreload, scoreFirstSample, scoreSecondSample, scoreThirdSample, intakeFromHP, depoFromHP1, depoFromHP2;
        scorePreload = follower.pathBuilder()
                .addPath(new Path(new BezierLine(startPose, firstSampleIntake)))
                .setLinearHeadingInterpolation(startPose.getHeading(), firstSampleIntake.getHeading(), 0.8)
                .setPathEndTimeoutConstraint(100)
                .build();
        scoreFirstSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(firstSampleIntake, secondSampleIntake)))
                .setLinearHeadingInterpolation(firstSampleIntake.getHeading(), secondSampleIntake.getHeading(), 0.6)
                .setPathEndTimeoutConstraint(100)
                .build();
        scoreSecondSample = follower.pathBuilder()
                .addPath(new BezierPoint(thirdSampleIntake))
                .setConstantHeadingInterpolation(thirdSampleIntake.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        scoreThirdSample = follower.pathBuilder()
                .addPath(new BezierPoint(thirdSampleIntake))
                .setConstantHeadingInterpolation(Math.toRadians(-4))
                .setPathEndTimeoutConstraint(0)
                .build();
        intakeFromHP = follower.pathBuilder()
                .addPath(new Path(new BezierLine(thirdSampleIntake, new Pose(10, 115, Math.toRadians(270)))))
                .setLinearHeadingInterpolation(scoreThirdSample.getPath(0).getHeadingGoal(1), HPIntake.getHeading())
                .setPathEndTimeoutConstraint(0)
                .addPath(new Path(new BezierLine(new Pose(10, 115, 0), HPIntake)))
                .setConstantHeadingInterpolation(HPIntake.getHeading())
                .setZeroPowerAccelerationMultiplier(4)
                .build();
        depoFromHP1 = follower.pathBuilder()
                .addPath(new Path(new BezierLine(HPIntake, HPDepo)))
                .setConstantHeadingInterpolation(HPDepo.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        depoFromHP2 = follower.pathBuilder()
                .addPath(new Path(new BezierLine(HPIntake, HPDepo)))
                .setConstantHeadingInterpolation(HPDepo.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();

        return Arrays.asList(scorePreload, scoreFirstSample, scoreSecondSample, scoreThirdSample, intakeFromHP, depoFromHP1, intakeFromHP, depoFromHP2);
    }
}
