package org.firstinspires.ftc.teamcode.pedroPathing.follower;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;

public class AutoSensorsPedro implements Runnable {

    public RobotRevAmpedCS robot;
    public boolean right_sensor_x = false, webcam_adjust = false, webcam_target_found = false;

    double rightmax = 0, rightmin = 0, rightavg = 0, righttotalavg = 0, rightsum = 0, rightcurrent = 0, rightcurrentcoverted1 = 0, rightcurrentconverted2 = 0, iterations = 0;
    public static double rightdistanceprevious = 0;

    double xpos, ypos, headingpos;

    double distanceWebcamToCenter_X = 0, distanceWebcamToCenter_Y = 6.5;
    double APRIL_TAG_X, APRIL_TAG_Y;

    public AutoSensorsPedro(RobotRevAmpedCS robotRevAmpedCS, AprilTagProcessor processor) {
        robot = robotRevAmpedCS;
        aprilTag = processor;
    }

    public static double rightdistance = 0.0;
    public AprilTagPoseFtc webcamPose;


    /**
     * The variable to store our instance of the AprilTag processor.
     */
    private AprilTagProcessor aprilTag;


    @Override
    public void run() {
        if (right_sensor_x) {
            rightcurrent = robot.RightUltrasonicSensor.getVoltage();
            //get distance
            if (rightcurrent < 1.5 && rightcurrent > 0) {
                if (rightmax == 0) {
                    rightmax = rightcurrent;
                } else if (rightmax < rightcurrent) {
                    rightmax = rightcurrent;
                }

                if (rightmin == 0) {
                    rightmin = rightcurrent;
                } else if (rightmin > rightcurrent) {
                    rightmin = rightcurrent;
                }

                if (righttotalavg == 0) {
                    righttotalavg = rightcurrent;
                    rightsum = rightcurrent;
                    iterations = 1;
                } else {
                    iterations++;
                    rightsum = rightcurrent + rightsum;
                    righttotalavg = rightsum/iterations;
                }
            }

            rightavg = (rightmin+rightmax)/2;
            rightdistanceprevious = rightdistance;
            rightdistance = (Math.pow(Math.sin(iterations*Math.PI/60),2)) * (rightavg * 90.18697 - 13.25137) + Math.pow(Math.cos(iterations*Math.PI/60),2) * ((((righttotalavg*6*1024/2.7)-300)/25.4) * 1.0028 - 0.8546);

        } else {
            rightavg = 0;
            rightmax = 0;
            rightmin = 0;
            rightsum = 0;
            rightcurrent = 0;
            rightcurrentcoverted1 = 0;
            rightcurrentconverted2 = 0;
            righttotalavg = 0;
            iterations = 0;
        }
        if (webcam_adjust) {
            telemetryAprilTag();
            xpos = (APRIL_TAG_X - webcamPose.x)*Math.abs(Math.sin(webcamPose.bearing));
            ypos = (APRIL_TAG_Y - webcamPose.y - distanceWebcamToCenter_Y)*Math.abs(Math.cos(webcamPose.bearing));
            headingpos = -Math.PI/2 - webcamPose.bearing;
        }

        try {
            Thread.sleep(200);
        } catch (InterruptedException e) {
            throw new RuntimeException(e);
        }
    }


    /**
     * Initialize the AprilTag processor.
     */


    /**
     * Add telemetry about AprilTag detections.
     */
    private void telemetryAprilTag() {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        webcam_target_found = false;
        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata != null) {
                webcam_target_found = true;
                webcamPose = detection.ftcPose;
                break;
            }
        }   // end for() loop

//        // Add "key" information to telemetry
//        telemetry.addLine("\nkey:\nXYZ = X (Right), Y (Forward), Z (Up) dist.");
//        telemetry.addLine("PRY = Pitch, Roll & Yaw (XYZ Rotation)");
//        telemetry.addLine("RBE = Range, Bearing & Elevation");

    }   // end method telemetryAprilTag()

}   // end class