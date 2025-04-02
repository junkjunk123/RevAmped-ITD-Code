package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.pedropathing.localization.Matrix;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.Point;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;

import java.util.ArrayList;
import java.util.Objects;
import java.util.stream.IntStream;

import revAmped.components.Hardware.HwDevice;
import revAmped.components.MathUtil.Vector3;

public class ITDWebcamNew implements HwDevice {
    public enum DetectionTarget {
        RED,
        BLUE,
        YELLOW,
        NONE
    }

    private boolean specimen = false;
    private DetectionTarget targetColor = DetectionTarget.NONE;
    private Point targetSample = new Point(0,0,1);
    private LLResult results = null;
    private String id;
    private Limelight3A webcam;
    private Pose currentRobotPose = null;
    public static final Matrix inverseHomographyMatrix = new Matrix(3,3);
    private double lowerXLim;
    private double higherXLim;

    public ITDWebcamNew(HardwareMap hardwareMap, String name) {
        id = name;
        webcam = hardwareMap.get(Limelight3A.class, name);
        webcam.setPollRateHz(10);
        webcam.pipelineSwitch(9);
        webcam.pause();
        inverseHomographyMatrix.set(0, new double[] {1.79717418e-02, -4.68828047e-03, -2.15348350e+00});
        inverseHomographyMatrix.set(1, new double[] {4.39926259e-04,  2.11105055e-02,  4.17250324e+00});
        inverseHomographyMatrix.set(2, new double[] {6.55800496e-06, -7.11519873e-04,  8.57915708e-01});
    }

    @Override
    public String getId() {
        return id;
    }

    public void start(DetectionTarget detectionTarget, boolean specimen) {
        this.specimen = specimen;
        currentRobotPose = null;
        this.targetColor = detectionTarget;
        webcam.start();
    }

    @Override
    public void update() {
        targetSample = null;
    }

    public void updateTargetSample(Pose currentRobotPose, double lowerXLim, double higherXLim) {
        this.currentRobotPose = currentRobotPose;
        this.lowerXLim = lowerXLim;
        this.higherXLim = higherXLim;

        ArrayList<Point> coordinates = computeDetection();

        if (coordinates.isEmpty()) {
            targetSample = null;
            return;
        }

        int minElementIndex = IntStream.range(0, coordinates.size())
                .reduce((i, j) -> coordinates.get(i).getX() < coordinates.get(j).getX() ? i : j)
                .orElse(0);
        targetSample = coordinates.get(minElementIndex);
    }

    public ArrayList<Point> computeDetection() {
        ArrayList<Point> coordinates = new ArrayList<>();

        if (targetColor != DetectionTarget.NONE) {
            results = webcam.getLatestResult();

            if (results != null && results.isValid()) {
                for (LLResultTypes.DetectorResult sample : results.getDetectorResults()) {
                    Point sampleCoordinates = new Point(sample.getTargetXPixels(), sample.getTargetYPixels());
                    sampleCoordinates = llPointToPedroPoint(sampleCoordinates);
                    String type = sample.getClassName();

                    if (valid(sampleCoordinates, type, sample.getConfidence())) {
                        coordinates.add(sampleCoordinates);
                    }
                }
            }
        }

        return coordinates;
    }

    public boolean valid(Point targetSample, String type, double confidence) {
        if (targetColor == DetectionTarget.RED && !Objects.equals(type, "red sample")) {
            return false;
        }

        if (targetColor == DetectionTarget.BLUE && !Objects.equals(type, "blue sample")) {
            return false;
        }

        if (targetColor == DetectionTarget.YELLOW && !Objects.equals(type, "yellow sample")) {
            return false;
        }

        if (targetSample.getY() > 22) {
            return false;
        }

        if (confidence < 30) {
            return false;
        }

        /*
        if (specimen) {
            if (!(currentRobotPose.getY() - lowerXLim <= targetSample.getX() && higherXLim - currentRobotPose.getY() >= targetSample.getY())) {
                return false;
            }
        } else {
            if (!(currentRobotPose.getX() - lowerXLim <= targetSample.getX() && higherXLim - currentRobotPose.getX() >= targetSample.getX())) {
                return false;
            }
        }

         */

        return true;
    }

    public Point llPointToPedroPoint(Point llPoint) {
        Vector3 coordinates = new Vector3(llPoint.getX(), llPoint.getY(), 1.0);
        coordinates = coordinates.multiplyByMatrix(inverseHomographyMatrix);
        return new Point(coordinates.x/coordinates.z, coordinates.y/coordinates.z);
    }

    public Point getTargetSample() {
        return targetSample;
    }

    public boolean isActive() {
        return targetColor != DetectionTarget.NONE;
    }

    public void pause() {
        webcam.pause();
        targetColor = DetectionTarget.NONE;
        currentRobotPose = null;
        results = null;
        targetSample = null;
    }

    public static DetectionColor targetColorToDetectionColor(DetectionTarget targetColor) {
        if (targetColor == DetectionTarget.RED) {
            return DetectionColor.Red;
        } else if (targetColor == DetectionTarget.BLUE) {
            return DetectionColor.Blue;
        } else if (targetColor == DetectionTarget.YELLOW) {
            return DetectionColor.Yellow;
        }

        return DetectionColor.None;
    }

    public DetectionColor targetColorToDetectionColor() {
        return ITDWebcamNew.targetColorToDetectionColor(targetColor);
    }

    public LLResult getResults() {
        return results;
    }
}
