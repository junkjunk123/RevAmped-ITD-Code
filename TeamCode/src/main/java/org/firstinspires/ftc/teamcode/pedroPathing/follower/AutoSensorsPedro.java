package org.firstinspires.ftc.teamcode.pedroPathing.follower;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

import revAmped.components.RobotRevAmpedCS;

public class AutoSensorsPedro implements Runnable {

    public RobotRevAmpedCS robot;
    public boolean right_sensor_x = false, webcam_adjust = false;

    double rightmax = 0, rightmin = 0, rightavg = 0, righttotalavg = 0, rightsum = 0, rightcurrent = 0, rightcurrentcoverted1 = 0, rightcurrentconverted2 = 0, iterations = 0;

    public AutoSensorsPedro(RobotRevAmpedCS robotRevAmpedCS, AprilTagProcessor processor) {
        robot = robotRevAmpedCS;
        aprilTag = processor;
    }

    public static double rightdistance = 0.0, webcam_distance_x = 0.0, webcam_distance_y = 0.0, webcam_distance_bearing = 0.0;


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
                } else {
                    rightsum = iterations;
                }
            }

            rightavg = (rightmin+rightmax)/2;

            rightcurrentcoverted1 = robot.RightUltrasonicSensor.getVoltage() * 90.18697 - 13.25137;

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
        webcam_distance = 0;

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata != null) {
                webcam_distance_x = detection.ftcPose.x;
                webcam_distance_y = detection.ftcPose.y;
                webcam_distance_bearing = detection.ftcPose.bearing;
                break;
            } else {
                webcam_distance = 0;
            }
        }   // end for() loop

//        // Add "key" information to telemetry
//        telemetry.addLine("\nkey:\nXYZ = X (Right), Y (Forward), Z (Up) dist.");
//        telemetry.addLine("PRY = Pitch, Roll & Yaw (XYZ Rotation)");
//        telemetry.addLine("RBE = Range, Bearing & Elevation");

    }   // end method telemetryAprilTag()

}   // end class