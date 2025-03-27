package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.pedropathing.localization.Matrix;
import com.pedropathing.pathgen.Point;
import com.pedropathing.pathgen.Vector;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.stream.DoubleStream;
import java.util.stream.IntStream;

import revAmped.components.MathUtil.Vector3;

import revAmped.components.Hardware.HwDevice;

public class ITDWebcamNew implements HwDevice {
    public enum DetectionTarget {
        RED,
        BLUE,
        YELLOW,
        NONE
    }

    private DetectionTarget targetColor = DetectionTarget.NONE;
    private Point targetSample = new Point(0,0,1);
    private LLResult results = null;
    private String id;
    private Limelight3A webcam;
    public static final Matrix inverseHomographyMatrix = new Matrix();

    public ITDWebcamNew(HardwareMap hardwareMap, String name) {
        id = name;
        webcam = hardwareMap.get(Limelight3A.class, name);
        webcam.setPollRateHz(100);
        webcam.pipelineSwitch(9);
        webcam.pause();
        inverseHomographyMatrix.set(1, new double[] {1.79717418e-02, -4.68828047e-03, -2.15348350e+00});
        inverseHomographyMatrix.set(2, new double[] {4.39926259e-04,  2.11105055e-02,  4.17250324e+00});
        inverseHomographyMatrix.set(3, new double[] {6.55800496e-06, -7.11519873e-04,  8.57915708e-01});
    }

    @Override
    public String getId() {
        return id;
    }

    public void start(DetectionTarget detectionTarget) {
        this.targetColor = detectionTarget;
        webcam.start();
    }

    @Override
    public void update() {
        targetSample = null;
    }

    private void updateTargetSample() {
        ArrayList<Point> coordinates = computeDetection();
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

                    if (valid(sampleCoordinates)) {
                        coordinates.add(sampleCoordinates);
                    }
                }
            }
        }

        return coordinates;
    }

    public boolean valid(Point targetSample) {
        return true;
    }

    public Point llPointToPedroPoint(Point llPoint) {
        Vector3 coordinates = new Vector3(llPoint.getX(), llPoint.getY(), 1.0);
        coordinates = coordinates.multiplyByMatrix(inverseHomographyMatrix);
        return new Point(coordinates.x/coordinates.z, coordinates.y/coordinates.z);
    }

    public Point getTargetSample() {
        if (targetSample == null) {
            updateTargetSample();
        }

        return targetSample;
    }
}
