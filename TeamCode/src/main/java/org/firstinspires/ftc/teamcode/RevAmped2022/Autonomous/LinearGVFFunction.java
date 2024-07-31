package org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous;

import com.acmerobotics.roadrunner.geometry.Pose2d;

import revAmped.GVF.GVFFunction;
import revAmped.GVF.StopPointList;

public class LinearGVFFunction extends GVFFunction {
    LinearGVFFunction(double[] f_x, double k, StopPointList controlPoints, Pose2d endPoint) {
        super(f_x, k, controlPoints, endPoint);
    }

    @Override
    public Pose2d calculateGuidanceVector(Pose2d currentPose) {
        return new Pose2d(currentPose.getX()+0.1, currentPose.getY()+0.1*f_x[1], currentPose.getHeading());
    }
    @Override
    public double calculateCurvature(Pose2d currentPose) {
        return f_x[1];
    }

}
