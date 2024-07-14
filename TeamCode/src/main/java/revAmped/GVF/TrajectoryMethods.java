package revAmped.GVF;

import static revAmped.GVF.GVFConstants.DESIRED_DISTANCE;
import static revAmped.GVF.GVFConstants.MAX_AUTO_SPEED;
import static revAmped.GVF.GVFConstants.MAX_AUTO_STRAFE;
import static revAmped.GVF.GVFConstants.MAX_AUTO_TURN;
import static revAmped.GVF.GVFConstants.SPEED_GAIN;
import static revAmped.GVF.GVFConstants.STRAFE_GAIN;
import static revAmped.GVF.GVFConstants.TURN_GAIN;

import com.acmerobotics.roadrunner.geometry.Pose2d;

import org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

import revAmped.purepursuit.util.Range;

public class TrajectoryMethods {
    public void waitWhileDrivingMilliseconds(double delay) { //milliseconds
        long timestamp = System.currentTimeMillis();

        while (System.currentTimeMillis() - timestamp < delay) {

        }
    }

    public void waitWithoutDrivingMilliseconds(double delay, SampleMecanumDrive drive) { //milliseconds
        long timestamp = System.currentTimeMillis();

        while (System.currentTimeMillis() - timestamp < delay) {
            pauseDriving(drive);
        }

        resumeDriving(drive);
    }

    public void pauseDriving(SampleMecanumDrive drive) {
        GVFFollower.isBusy = true;
        drive.setPowers(0,0,0,0);
    }

    public void resumeDriving(SampleMecanumDrive drive) {
        GVFFollower.isBusy = false;
        drive.setPowers(0,0,0,0);
    }

    //turns the robot theta radians
    //note that theta is a value in radians between -pi to pi
    public void turnRadians(Double theta, Pose2d currentPos, SampleMecanumDrive drive) {
        Range.clip(theta, -Math.PI, Math.PI);
        pauseDriving(drive);

        while (Math.abs(currentPos.getHeading()+theta - drive.getPoseEstimate().getHeading())<GVFConstants.pathEndHeadingConstraint) {
            if (theta > 0) {
                drive.setPowers(-1,-1,1,1);
            } else {
                drive.setPowers(1,1,-1,-1);
            }
        }

        resumeDriving(drive);
    }

    public void moveRobot(SampleMecanumDrive mdrive, double x, double y, double yaw) {
        // Calculate wheel powers.
        double leftBackPower    =  x -y -yaw;
        double rightBackPower   =  x +y +yaw;
        double leftFrontPower     =  x +y -yaw;
        double rightFrontPower    =  x -y +yaw;

        mdrive.setPowers(leftFrontPower, leftBackPower, rightFrontPower, rightBackPower);
    }

    public void runToAprilTag(SampleMecanumDrive mdrive, AprilTagProcessor aprilTag,
                              int desiredTagId) {
        boolean targetFound = false;
        AprilTagDetection desiredTag = null;

        // Step through the list of detected tags and look for a matching tag
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        for (AprilTagDetection detection : currentDetections) {
            // Look to see if we have size info on this tag.
            if (detection.metadata != null) {
                //  Check to see if we want to track towards this tag.
                if ((desiredTagId < 0) || (detection.id == desiredTagId)) {
                    // Yes, we want to use this tag.
                    targetFound = true;
                    desiredTag = detection;
                    break;  // don't look any further.
                }
            }
        }

        if (targetFound) {

            // Determine heading, range and Yaw (tag image rotation) error so we can use them to control the robot automatically.
            double rangeError = (desiredTag.ftcPose.range - DESIRED_DISTANCE);
            double headingError = desiredTag.ftcPose.bearing;
            double yawError = desiredTag.ftcPose.yaw;

            // Use the speed and turn "gains" to calculate how we want the robot to move.
            double drive = com.qualcomm.robotcore.util.Range.clip(rangeError * SPEED_GAIN, -MAX_AUTO_SPEED, MAX_AUTO_SPEED);
            double turn = com.qualcomm.robotcore.util.Range.clip(headingError * TURN_GAIN, -MAX_AUTO_TURN, MAX_AUTO_TURN);
            double strafe = com.qualcomm.robotcore.util.Range.clip(-yawError * STRAFE_GAIN, -MAX_AUTO_STRAFE, MAX_AUTO_STRAFE);

            // Apply desired axes motions to the drivetrain.
            moveRobot(mdrive, drive, strafe, turn);
        }
    }


//turns the robot theta degrees
    //note that theta is a value in radians between -180 to 180
    private void turnDegrees(Double theta, Pose2d currentPos, SampleMecanumDrive drive) {

        double thetarad = Math.toRadians(theta);

        Range.clip(thetarad, -Math.PI, Math.PI);
        pauseDriving(drive);

        while (Math.abs(currentPos.getHeading()+thetarad - drive.getPoseEstimate().getHeading())<GVFConstants.pathEndHeadingConstraint) {
            if (thetarad > 0) {
                drive.setPowers(-1,-1,1,1);
            } else {
                drive.setPowers(1,1,-1,-1);
            }
        }

        resumeDriving(drive);
    }

    //strafing perpendicular to robot's heading
    //length is in inches and can be positive (to go left) or negative (to go right)
    private void strafeInches(Double length, Pose2d currentPos, SampleMecanumDrive drive) {
        pauseDriving(drive);

        while (Math.abs(currentPos.getY()-drive.getPoseEstimate().getY()) < length) {
            if (length > 0) {
                drive.setStrafePower(1, -1);
            } else {
                drive.setStrafePower(-1, 1);
            }
        }

        resumeDriving(drive);
    }

    private void strafeInchesWhileTurnRadians(Double length, Double turn, Pose2d currentPos, SampleMecanumDrive drive) {
        pauseDriving(drive);

        float sin, cos, max;
        double leftfront, leftrear, rightfront, rightrear;

        boolean reachedtarget = false;

        while (Math.abs(currentPos.getY()-drive.getPoseEstimate().getY()) < length) {
            if (length > 0) {
                double theta = 0;

                sin = (float) Math.sin(theta - Math.PI/4);
                cos = (float) Math.cos(theta - Math.PI/4);
                max = Math.max(Math.abs(sin),Math.abs(cos));

                if (turn > 0) {
                    leftfront = cos / max + turn;
                    leftrear = sin / max + turn;
                    rightfront = sin / max - turn;
                    rightrear = sin / max - turn;

                    leftfront /= 1+Math.abs(turn);
                    leftrear /= 1+Math.abs(turn);
                    rightfront /= 1+Math.abs(turn);
                    rightrear /= 1+Math.abs(turn);

                    drive.setPowers(leftfront,leftrear,rightfront,rightrear);
                } else {
                    leftfront = cos / max - turn;
                    leftrear = sin / max - turn;
                    rightfront = sin / max + turn;
                    rightrear = sin / max + turn;

                    leftfront /= 1+Math.abs(turn);
                    leftrear /= 1+Math.abs(turn);
                    rightfront /= 1+Math.abs(turn);
                    rightrear /= 1+Math.abs(turn);

                    drive.setPowers(leftfront,leftrear,rightfront,rightrear);
                }
            } else {
                double theta = Math.PI;

                sin = (float) Math.sin(theta - Math.PI/4);
                cos = (float) Math.cos(theta - Math.PI/4);
                max = Math.max(Math.abs(sin),Math.abs(cos));

                if (turn > 0) {
                    leftfront = cos / max + turn;
                    leftrear = sin / max + turn;
                    rightfront = sin / max - turn;
                    rightrear = sin / max - turn;

                    leftfront /= 1+Math.abs(turn);
                    leftrear /= 1+Math.abs(turn);
                    rightfront /= 1+Math.abs(turn);
                    rightrear /= 1+Math.abs(turn);

                    drive.setPowers(leftfront,leftrear,rightfront,rightrear);
                } else {
                    leftfront = cos / max - turn;
                    leftrear = sin / max - turn;
                    rightfront = sin / max + turn;
                    rightrear = sin / max + turn;

                    leftfront /= 1+Math.abs(turn);
                    leftrear /= 1+Math.abs(turn);
                    rightfront /= 1+Math.abs(turn);
                    rightrear /= 1+Math.abs(turn);

                    drive.setPowers(leftfront,leftrear,rightfront,rightrear);
                }
            }
        }

        while (MathFunctions.deltaHeadingUnsigned(drive.getPoseEstimate().getHeading(),currentPos.getHeading()+turn) < FollowerConstants.pathEndHeadingConstraint) {
            turnRadians(MathFunctions.deltaHeading(drive.getPoseEstimate().getHeading(),currentPos.getHeading()+turn),drive.getPoseEstimate(), drive);
        }

        resumeDriving(drive);
    }

    //strafing along roadrunner's y-axis
    //length is in inches and can be positive (to go left) or negative (to go right)
    private void strafeYAxisInches(Double length, Pose2d currentPos, SampleMecanumDrive drive) {
        pauseDriving(drive);

        float sin, cos, max;

        while (Math.abs(currentPos.getY()-drive.getPoseEstimate().getY()) < length) {
            if (length > 0) {
                double theta = Math.PI-currentPos.getHeading();

                if (theta <= -2*Math.PI) {
                    theta = theta + 2*Math.PI;
                }

                sin = (float) Math.sin(theta - Math.PI/4);
                cos = (float) Math.cos(theta - Math.PI/4);
                max = Math.max(Math.abs(sin),Math.abs(cos));

                drive.setStrafePower(cos/max,sin/max);

            } else {
                double theta = -currentPos.getHeading();

                sin = (float) Math.sin(theta - Math.PI/4);
                cos = (float) Math.cos(theta - Math.PI/4);
                max = Math.max(Math.abs(sin),Math.abs(cos));

                drive.setStrafePower(cos/max,sin/max);
            }
        }

        resumeDriving(drive);
    }

    private void strafeYAxisInchesWithTurnRadians(Double length, Double turn, Pose2d currentPos, SampleMecanumDrive drive) {
        pauseDriving(drive);

        float sin, cos, max;
        double leftfront, leftrear, rightfront, rightrear;

        boolean reachedTarget = false;

        while (Math.abs(currentPos.getY()-drive.getPoseEstimate().getY()) < length) {
            if (length > 0) {
                double theta = Math.PI-currentPos.getHeading();

                if (theta <= -2*Math.PI) {
                    theta = theta + 2*Math.PI;
                }

                sin = (float) Math.sin(theta - Math.PI/4);
                cos = (float) Math.cos(theta - Math.PI/4);
                max = Math.max(Math.abs(sin),Math.abs(cos));

                if (turn > 0) {
                    leftfront = cos / max + turn;
                    leftrear = sin / max + turn;
                    rightfront = sin / max - turn;
                    rightrear = sin / max - turn;

                    leftfront /= 1+Math.abs(turn);
                    leftrear /= 1+Math.abs(turn);
                    rightfront /= 1+Math.abs(turn);
                    rightrear /= 1+Math.abs(turn);

                    drive.setPowers(leftfront,leftrear,rightfront,rightrear);
                } else {
                    leftfront = cos / max - turn;
                    leftrear = sin / max - turn;
                    rightfront = sin / max + turn;
                    rightrear = sin / max + turn;

                    leftfront /= 1+Math.abs(turn);
                    leftrear /= 1+Math.abs(turn);
                    rightfront /= 1+Math.abs(turn);
                    rightrear /= 1+Math.abs(turn);

                    drive.setPowers(leftfront,leftrear,rightfront,rightrear);
                }

            } else {
                double theta = -currentPos.getHeading();

                sin = (float) Math.sin(theta - Math.PI/4);
                cos = (float) Math.cos(theta - Math.PI/4);
                max = Math.max(Math.abs(sin),Math.abs(cos));

                if (turn > 0) {
                    leftfront = cos / max + turn;
                    leftrear = sin / max + turn;
                    rightfront = sin / max - turn;
                    rightrear = sin / max - turn;

                    leftfront /= 1+Math.abs(turn);
                    leftrear /= 1+Math.abs(turn);
                    rightfront /= 1+Math.abs(turn);
                    rightrear /= 1+Math.abs(turn);

                    drive.setPowers(leftfront,leftrear,rightfront,rightrear);
                } else {
                    leftfront = cos / max - turn;
                    leftrear = sin / max - turn;
                    rightfront = sin / max + turn;
                    rightrear = sin / max + turn;

                    leftfront /= 1+Math.abs(turn);
                    leftrear /= 1+Math.abs(turn);
                    rightfront /= 1+Math.abs(turn);
                    rightrear /= 1+Math.abs(turn);

                    drive.setPowers(leftfront,leftrear,rightfront,rightrear);
                }
            }
        }

        while (MathFunctions.deltaHeadingUnsigned(drive.getPoseEstimate().getHeading(),currentPos.getHeading()+turn) < FollowerConstants.pathEndHeadingConstraint) {
            turnRadians(MathFunctions.deltaHeading(drive.getPoseEstimate().getHeading(),currentPos.getHeading()+turn),drive.getPoseEstimate(), drive);
        }

        resumeDriving(drive);
    }
}