package org.firstinspires.ftc.teamcode.pedroPathing.constants;

import com.pedropathing.localization.Localizers;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.util.CustomFilteredPIDFCoefficients;
import com.pedropathing.util.CustomPIDFCoefficients;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public class FConstants {
    static {
        FollowerConstants.localizers = Localizers.PINPOINT;

        FollowerConstants.leftFrontMotorName = "motor_lf";
        FollowerConstants.leftRearMotorName = "motor_lb";
        FollowerConstants.rightFrontMotorName = "motor_rf";
        FollowerConstants.rightRearMotorName = "motor_rb";

        FollowerConstants.leftFrontMotorDirection = DcMotorSimple.Direction.REVERSE;
        FollowerConstants.leftRearMotorDirection = DcMotorSimple.Direction.REVERSE;
        FollowerConstants.rightFrontMotorDirection = DcMotorSimple.Direction.FORWARD;
        FollowerConstants.rightRearMotorDirection = DcMotorSimple.Direction.FORWARD;

        FollowerConstants.mass = 16.091;

        FollowerConstants.xMovement = 71.484709762972073333333333333333;
        FollowerConstants.yMovement = 56.260143095897930333333333333333;

        FollowerConstants.forwardZeroPowerAcceleration = -25.098215913077163833333333333333;
        FollowerConstants.lateralZeroPowerAcceleration = -70.550335051256134285714285714286;

        FollowerConstants.translationalPIDFCoefficients = new CustomPIDFCoefficients(
                0.039,
                0,
                0,
                0);
        FollowerConstants.useSecondaryTranslationalPID = true;
        FollowerConstants.translationalPIDFFeedForward = 0.015;

        FollowerConstants.secondaryTranslationalPIDFCoefficients = new CustomPIDFCoefficients(
                0.62,
                0,
                0.005,
                0); // Not being used, @see useSecondaryTranslationalPID
        FollowerConstants.secondaryTranslationalPIDFFeedForward = 0.015;

        FollowerConstants.headingPIDFCoefficients = new CustomPIDFCoefficients(
                0.8,
                0,
                0,
                0);
        FollowerConstants.headingPIDFFeedForward = 0.01;
        FollowerConstants.useSecondaryHeadingPID = true;
        FollowerConstants.secondaryHeadingPIDFCoefficients = new CustomPIDFCoefficients(
                6,
                0,
                0.1,
                0); // Not being used, @see useSecondaryHeadingPID
        FollowerConstants.secondaryHeadingPIDFFeedForward = 0.015;

        FollowerConstants.drivePIDFCoefficients = new CustomFilteredPIDFCoefficients(
                0.0056,
                0.000003,
                0.0000079,
                0.6,
                0);
        FollowerConstants.drivePIDFFeedForward = 0.0175;
        FollowerConstants.useSecondaryDrivePID = true;
        FollowerConstants.secondaryDrivePIDFCoefficients = new CustomFilteredPIDFCoefficients(
                0.05,
                0.000006,
                0.000002,
                0.6,
                0);; // Not being used, @see useSecondaryDrivePID
        FollowerConstants.secondaryDrivePIDFFeedForward = 0.0175;
        FollowerConstants.zeroPowerAccelerationMultiplier = 4;
        FollowerConstants.centripetalScaling = 0.000275;

        FollowerConstants.pathEndTimeoutConstraint = 500;
        FollowerConstants.pathEndTValueConstraint = 0.995;
        FollowerConstants.pathEndVelocityConstraint = 0.1;
        FollowerConstants.pathEndTranslationalConstraint = 0.1;
        FollowerConstants.pathEndHeadingConstraint = 0.007;
    }
}