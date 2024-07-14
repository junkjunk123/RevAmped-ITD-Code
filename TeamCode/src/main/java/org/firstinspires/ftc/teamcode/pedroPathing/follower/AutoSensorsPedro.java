package org.firstinspires.ftc.teamcode.pedroPathing.follower;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

import revAmped.components.RobotRevAmpedCS;

public class AutoSensorsPedro implements Runnable {

    public RobotRevAmpedCS robot;
    public boolean right_sensor_x = false, webcam_adjust_y = false;

    public AutoSensorsPedro(RobotRevAmpedCS robotRevAmpedCS, AprilTagProcessor processor) {
        robot = robotRevAmpedCS;
        aprilTag = processor;
    }

    public static double rightdistance = 0.0, webcam_distance = 0.0;


    /**
     * The variable to store our instance of the AprilTag processor.
     */
    private AprilTagProcessor aprilTag;


    @Override
    public void run() {
        if (right_sensor_x) {
            //get distance
            if (robot.RightUltrasonicSensor.getVoltage() < 1.5) {
                rightdistance = (robot.RightUltrasonicSensor.getVoltage() - 0.208) * 4 / 0.0365 + 6;
            } else {
                rightdistance = 0.0;
            }
        }
        if (webcam_adjust_y) {
            telemetryAprilTag();
            //get distance
            webcam_distance = 0.0;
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
                webcam_distance = detection.ftcPose.y;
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