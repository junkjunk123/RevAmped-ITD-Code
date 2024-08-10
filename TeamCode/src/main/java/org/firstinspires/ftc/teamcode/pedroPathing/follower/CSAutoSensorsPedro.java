package org.firstinspires.ftc.teamcode.pedroPathing.follower;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.opencv.core.Mat;

import java.util.List;

public class CSAutoSensorsPedro implements Runnable {

    public HardwareMap map;
    public volatile boolean right_sensor_x = false, webcam_back = false;
    public volatile boolean webcam_target_found = false;
    public AnalogInput rightUltraSonicSensor;
    double rightmax = 0, rightmin = 0, rightavg = 0, righttotalavg = 0, rightsum = 0, rightcurrent = 0, rightcurrentcoverted1 = 0, rightcurrentconverted2 = 0, iterations = 0;
    boolean notWorking = false;
    public double xpos, ypos, headingpos;

    double distanceWebcamToCenter_Y = 7.225, distanceRightSensorToCenter = 6.5;
    double APRIL_TAG_X, APRIL_TAG_Y;

    VisionPortal visionPortal;

    public CSAutoSensorsPedro(HardwareMap hardwareMap) {
        initAprilTag(hardwareMap);
        rightUltraSonicSensor = hardwareMap.get(AnalogInput.class, "RightUltrasonicSensor");
    }

    public double rightdistance = 0.0;
    public AprilTagPoseFtc webcamPose;
    /**
     * The variable to store our instance of the AprilTag processor.
     */
    private AprilTagProcessor aprilTag;

    private void initAprilTag(HardwareMap hardwareMap) {

        // Create the AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder()
                //.setDrawAxes(false)
                //.setDrawCubeProjection(false)
                //.setDrawTagOutline(true)
                // .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getCenterStageTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)

                // == CAMERA CALIBRATION ==
                // If you do not manually specify calibration parameters, the SDK will attempt
                // to load a predefined calibration for your camera.
                // get these values by running opencv-python, file name camera.py with 1280x720 res
                .setLensIntrinsics(1046.846, 1108.509, 609.985, 675.995)
                // ... these parameters are fx, fy, cx, cy.

                .build();

        // Create the vision portal by using a builder.
        VisionPortal.Builder builder = new VisionPortal.Builder();

        // Set the camera (webcam vs. built-in RC phone camera).
//        if (USE_WEBCAM) {
        builder.setCamera(hardwareMap.get(WebcamName.class, "webcam"));
//        } else {
//            builder.setCamera(BuiltinCameraDirection.BACK);
//        }

        // Choose a camera resolution. Not all cameras support all resolutions.
        //builder.setCameraResolution(new Size(640, 480));

        // Enable the RC preview (LiveView).  Set "false" to omit camera monitoring.
        //builder.enableCameraMonitoring(true);

        // Set the stream format; MJPEG uses less bandwidth than default YUY2.
        //builder.setStreamFormat(VisionPortal.StreamFormat.YUY2);

        // Choose whether or not LiveView stops if no processors are enabled.
        // If set "true", monitor shows solid orange screen if no processors enabled.
        // If set "false", monitor shows camera view without annotations.
        //builder.setAutoStopLiveView(false);

        // Set and enable the processor.
        builder.addProcessor(aprilTag);

        // Build the Vision Portal, using the above settings.
        visionPortal = builder.build();

        // Disable or re-enable the aprilTag processor at any time.
        //visionPortal.setProcessorEnabled(aprilTag, true);

    }   // end method initAprilTag()

    @Override
    public void run() {
        if (right_sensor_x) {
            rightcurrent = rightUltraSonicSensor.getVoltage();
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
            } else {
                notWorking = true;
            }

            if (!notWorking) {
                rightavg = (rightmin + rightmax) / 2;
                rightdistance = (Math.pow(Math.sin(iterations * Math.PI / 60), 2)) * (rightavg * 90.18697 - 13.25137) + Math.pow(Math.cos(iterations * Math.PI / 60), 2) * ((((righttotalavg * 6 * 1024 / 2.7) - 300) / 25.4) * 1.0028 - 0.8546);
            } else {
                rightdistance = 0;
            }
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
        if (webcam_back) {
            telemetryAprilTag();
            double slope = webcamPose.y/webcamPose.x;

            if (webcamPose.x == 0) {
                headingpos = Math.toRadians(270);
            } else if (slope > 0){
                headingpos = Math.atan(slope) + webcamPose.bearing;
            } else {
                headingpos = Math.toRadians(180) - Math.atan(slope) - webcamPose.bearing;
            }

            xpos = (APRIL_TAG_X - webcamPose.x)+Math.abs(Math.cos(headingpos))*distanceWebcamToCenter_Y*Math.signum(headingpos+Math.PI/2);
            ypos = (APRIL_TAG_Y - webcamPose.y)-Math.abs(Math.sin(headingpos))*distanceWebcamToCenter_Y;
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