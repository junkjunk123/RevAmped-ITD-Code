package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;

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
    private LLResultTypes.ColorResult colorResult;
    private LLResult results;
    private final double mountAngleDegrees;
    private final double heightAboveGround;
    private static double HEIGHT_OF_SAMPLE = 0.5; //TODO: Measure
    private final MovingAverage averageDetectionMagnitude;
    private final MovingAverage averageDetectionAngle;

    public ITDWebcam(HardwareMap hardwareMap, String name, double mountAngleDegrees, double heightAboveGround) {
        super(name);
        webcam = hardwareMap.get(Limelight3A.class,name);
        this.mountAngleDegrees = mountAngleDegrees;
        this.heightAboveGround = heightAboveGround;
        webcam.setPollRateHz(100);
        averageDetectionMagnitude = new MovingAverage(5);
        averageDetectionAngle = new MovingAverage(5);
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
        webcam.pipelineSwitch(3);
        targetColor = DetectionTarget.BlueAndYellow;
        webcam.start();
    }

    private void detectRedAndYellowSamples() {
        webcam.pipelineSwitch(4);
        targetColor = DetectionTarget.RedAndYellow;
        webcam.start();
    }

    private DetectionTarget getTargetColor() {
        return targetColor;
    }

    public void pause() {
        webcam.pause();
        targetColor = DetectionTarget.NONE;
        averageDetectionMagnitude.reset();
        averageDetectionAngle.reset();
    }

    public void update() {
        if (targetColor != DetectionTarget.NONE && results.getStaleness() > 100) {
            results = webcam.getLatestResult();
            colorResult = results.getColorResults().get(0);
            Vector detectionVector = vectorToTarget();

            if ((averageDetectionMagnitude.sameAsPrevious(detectionVector.getMagnitude()) || averageDetectionAngle.sameAsPrevious(detectionVector.getTheta())) && detectionVector.getMagnitude() > 0) {
                averageDetectionMagnitude.addData(detectionVector.getMagnitude());
                averageDetectionMagnitude.addData(detectionVector.getMagnitude());
            }
        }
    }

    public void update(boolean avoidOtherAllianceCrossover, boolean left) {
        if (targetColor != DetectionTarget.NONE && results.getStaleness() > 100) {
            results = webcam.getLatestResult();
            colorResult = results.getColorResults().get(0);
            Vector detectionVector = vectorToTarget();

            if ((averageDetectionMagnitude.sameAsPrevious(detectionVector.getMagnitude()) || averageDetectionAngle.sameAsPrevious(detectionVector.getTheta())) && detectionVector.getMagnitude() > 0) {
                //if (!avoidOtherAllianceCrossover || (left > ))
                averageDetectionMagnitude.addData(detectionVector.getMagnitude());
                averageDetectionMagnitude.addData(detectionVector.getMagnitude());
            }
        }
    }

    public LLResultTypes.ColorResult getResults() {
        return colorResult;
    }

    public Vector vectorToTarget() {
        //double theta = Math.atan2((colorResult.getTargetXPixels() - 159.5) / 80 * Math.tan(27.0), 1);
        double angleX = colorResult.getTargetXDegrees();
        double angleY = colorResult.getTargetYDegrees();
        //double horizontalAngle = Math.atan2(Math.sin(Math.toRadians(angleY)), Math.cos(Math.toRadians(angleX)));
        double distance = (HEIGHT_OF_SAMPLE - heightAboveGround)/Math.tan(Math.toRadians(angleY - Math.abs(mountAngleDegrees)));

        return new Vector(distance, Math.toRadians(angleX));
    }

    public void start(DetectionTarget detectionTarget, int period) {
        averageDetectionMagnitude.reset();
        averageDetectionMagnitude.setPeriod(period);
        averageDetectionAngle.reset();
        averageDetectionAngle.setPeriod(period);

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
        return averageDetectionMagnitude.isCompleted();
    }

    public Vector getDetectionVector() {
        return new Vector(averageDetectionMagnitude.getMovingAverageForNum(), averageDetectionAngle.getMovingAverageForNum());
    }
}
