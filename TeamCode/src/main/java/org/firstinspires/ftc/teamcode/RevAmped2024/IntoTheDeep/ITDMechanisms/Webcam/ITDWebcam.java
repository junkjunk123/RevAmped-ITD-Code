package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;

import java.util.Collections;
import java.util.List;

import revAmped.components.Hardware.HwDevice;
import revAmped.components.MathUtil.MovingAverage;

public class ITDWebcam extends HwDevice {
    public final Limelight3A webcam;
    public enum DetectionTarget {
        Blue,
        Red,
        Yellow,
        BlueAndYellow,
        RedAndYellow,
        NONE
    }

    private DetectionTarget targetColor;
    //private LLResultTypes.ColorResult colorResult;
    private Vector detectionVector;
    private LLResult results;
    /*
    private final MovingAverage averageDetectionMagnitude;
    private final MovingAverage averageDetectionAngle;

     */

    public ITDWebcam(HardwareMap hardwareMap, String name) {
        super(name);
        webcam = hardwareMap.get(Limelight3A.class,name);
        webcam.setPollRateHz(100);
        //averageDetectionMagnitude = new MovingAverage(5);
        //averageDetectionAngle = new MovingAverage(5);
        //colorResult = null;
        results = null;
        detectionVector = new Vector();
    }

    //TODO: MAKE IT LEFTMOST or RIGHTMOST detection so as to not cross into other half of the field

    private void detectBlueSamples() {
        webcam.pipelineSwitch(0); //TODO: Change Pipeline Numbers
        targetColor = DetectionTarget.Blue;
        webcam.start();
    }

    private void detectRedSamples() {
        webcam.pipelineSwitch(1);
        targetColor = DetectionTarget.Red;
        webcam.start();
    }

    private void detectYellowSamples() {
        webcam.pipelineSwitch(2);
        targetColor = DetectionTarget.Yellow;
        webcam.start();
    }

    private void detectBlueAndYellowSamples() {
        webcam.pipelineSwitch(4);
        targetColor = DetectionTarget.BlueAndYellow;
        webcam.start();
    }

    private void detectRedAndYellowSamples() {
        webcam.pipelineSwitch(3);
        targetColor = DetectionTarget.RedAndYellow;
        webcam.start();
    }

    private DetectionTarget getTargetColor() {
        return targetColor;
    }

    public void pause() {
        webcam.pause();
        targetColor = DetectionTarget.NONE;
        detectionVector = new Vector();
        //colorResult = null;
        //averageDetectionMagnitude.reset();
        //averageDetectionAngle.reset();
    }

    public void update() {
        update(false, false);
    }

    public void update(boolean avoidOtherAllianceCrossover, boolean left) {
        if (targetColor != DetectionTarget.NONE) {
            results = webcam.getLatestResult();

            if (results != null && results.isValid()) {
                //colorResult = results.getColorResults().get(0);
                Vector targetVector = new Vector(0, Math.PI);

                for (LLResultTypes.ColorResult cr : results.getColorResults()) {
                    Vector detectionVector = vectorToTarget(cr);

                    if (Math.abs(angleNormalizer(detectionVector.getTheta())) < Math.abs(angleNormalizer(targetVector.getTheta())) && detectionVector.getMagnitude() > 0) {
                        if (avoidOtherAllianceCrossover) {
                            if ((angleNormalizer(detectionVector.getTheta()) < 0 && left) || (angleNormalizer(detectionVector.getTheta()) > 0 && !left)) {
                                targetVector = detectionVector;
                            }
                        } else {
                            targetVector = detectionVector;
                        }
                    }
                }

                detectionVector = targetVector;

                /*
                if ((!averageDetectionMagnitude.sameAsPrevious(detectionVector.getMagnitude()) || !averageDetectionAngle.sameAsPrevious(detectionVector.getTheta())) && detectionVector.getMagnitude() > 0) {
                    //if (!avoidOtherAllianceCrossover || (left > ))
                    averageDetectionMagnitude.addData(detectionVector.getMagnitude());
                    averageDetectionAngle.addData(detectionVector.getTheta());
                }

                 */
            }
        }
    }

    /*
    public LLResultTypes.ColorResult getColorResults() {
        return colorResult;
    }
     */
    private double angleNormalizer(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    public boolean turnNeeded(double distance, double theta) {
        /*
        if (distance * Math.abs(Math.cos(theta)) < 4.88f) {
            return false;
        }

        return true;

         */

        return true;
    }

    public LLResult getLatestResults() {
        return results;
    }

    public Vector vectorToTarget(LLResultTypes.ColorResult colorResult) {
        if (colorResult != null) {
            double angleX = Math.toRadians(colorResult.getTargetXDegrees());
            double theta = angleX;
            double angleY = Math.toRadians(colorResult.getTargetYDegrees());
            //double horizontalAngle = Math.atan2(Math.sin(angleY), Math.cos(angleX));
            double distance = (ITDConstants.HEIGHT_OF_SAMPLE/2 - ITDConstants.HEIGHT_ABOVE_GROUND) / Math.tan((angleY - Math.toRadians(Math.abs(ITDConstants.MOUNT_ANGLE))));

            if (!turnNeeded(distance, Math.toRadians(angleX))) {
                theta = 0;
            }

            return new Vector(distance, theta);
        } else {
            return new Vector();
        }
    }

    public void start(DetectionTarget detectionTarget) {
        /*
        averageDetectionMagnitude.reset();
        averageDetectionMagnitude.setPeriod(period);
        averageDetectionAngle.reset();
        averageDetectionAngle.setPeriod(period);

         */

        if (detectionTarget == DetectionTarget.Blue) {
            detectBlueSamples();
        } else if (detectionTarget == DetectionTarget.Red){
            detectRedSamples();
        } else if (detectionTarget == DetectionTarget.NONE) {
            pause();
        } else if (detectionTarget == DetectionTarget.BlueAndYellow) {
            detectBlueAndYellowSamples();
        } else if (detectionTarget == DetectionTarget.RedAndYellow) {
            detectRedAndYellowSamples();
        } else if (detectionTarget == DetectionTarget.Yellow) {
            detectYellowSamples();
        }
    }

    public boolean periodCompleted() {
        if (detectionVector.getMagnitude() > 5) {
            return true;
        } return false;
    }

    public Vector getDetectionVector() {
        return detectionVector;
        //return new Vector(averageDetectionMagnitude.getMovingAverageForNum(), averageDetectionAngle.getMovingAverageForNum());
    }
}
