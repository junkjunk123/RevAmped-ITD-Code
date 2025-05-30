package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "Limelight coordinate detection", group = "Test")
public class LimelightCoordinateDetection extends LinearOpMode {

    private Limelight3A limelight;

    // Inverse homography matrix (image -> ground) as a 2D array
    private static final double[][] INVERSE_HOMOGRAPHY = {
            { 8.74513843e-03,  4.16435163e-03, -1.94475221e+00 },
            { -6.26884315e-05, -4.80697456e-03,  5.66218648e+00 },
            { -3.94370998e-05,  6.96685477e-04,  1.62837791e-01 }
    };

    // --- Sampling parameters ---
    private static final int SAMPLE_COUNT         = 3;     // how many to pick once we find a window
    private static final double CONFIDENCE_THRESH = 0;  // minimum confidence CHANGE LATER

    // Vertical bounds of our “sweet zone” (you can adjust or set to full height)
    private static final double SWEET_ZONE_MIN_Y = 0.0; //CHANGE LATER
    private static final double SWEET_ZONE_MAX_Y = 640.0; //CHANGE LATER

    // Horizontal sliding‐window parameters
    private static final int    IMAGE_WIDTH_PX   = 640;    // camera resolution width CHANGE LATER
    private static final double INTAKE_WIDTH_PX  = 640.0;  // width of robot intake in pixels CHANGE LATER

    // Which sample colors to consider (user edits this list)
    private static final List<String> ALLOWED_SAMPLE_NAMES =
            List.of("yellow sample", "red sample", "blue sample");

    @Override
    public void runOpMode() throws InterruptedException {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        telemetry.setMsTransmissionInterval(11);
        limelight.pipelineSwitch(9);
        limelight.start();

        RobotLog.d("LimeLightCoordinateReadings: Limelight started. Waiting for start...");
        telemetry.addData("Status", "Limelight started. Waiting for start...");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                List<LLResultTypes.DetectorResult> detectors = result.getDetectorResults();
                if (detectors != null && !detectors.isEmpty()) {
                    // 0) filter by sample name
                    List<LLResultTypes.DetectorResult> allowed = new ArrayList<>();
                    for (LLResultTypes.DetectorResult d : detectors) {
                        String name = d.getClassName().toLowerCase(Locale.ROOT);
                        if (ALLOWED_SAMPLE_NAMES.contains(name)) {
                            allowed.add(d);
                        }
                    }

                    // 1) sliding‐window across X
                    int   windows = (int)Math.ceil(IMAGE_WIDTH_PX / INTAKE_WIDTH_PX);
                    List<LLResultTypes.DetectorResult> windowHits = new ArrayList<>();
                    int foundWindow = -1;

                    for (int w = 0; w < windows; w++) {
                        double minX = w * INTAKE_WIDTH_PX;
                        double maxX = Math.min(minX + INTAKE_WIDTH_PX, IMAGE_WIDTH_PX);

                        windowHits.clear();
                        for (LLResultTypes.DetectorResult d : allowed) {
                            double tx = d.getTargetXPixels();
                            double ty = d.getTargetYPixels();
                            if (tx >= minX && tx < maxX
                                    && ty >= SWEET_ZONE_MIN_Y && ty <= SWEET_ZONE_MAX_Y
                                    && d.getConfidence() > CONFIDENCE_THRESH) {
                                windowHits.add(d);
                            }
                        }
                        if (!windowHits.isEmpty()) {
                            foundWindow = w;
                            break;
                        }
                    }

                    if (foundWindow < 0) {
                        telemetry.addData("SlidingWindow", "No allowed samples found in any window");
                    } else {
                        telemetry.addData("SlidingWindow",
                                "Found in window #" + foundWindow +
                                        " [x=" + (foundWindow*INTAKE_WIDTH_PX) +
                                        "–" + (Math.min((foundWindow+1)*INTAKE_WIDTH_PX, IMAGE_WIDTH_PX)) + ")");

                        // 2) sort that window's hits by confidence descending
                        windowHits.sort((d1,d2) ->
                                Double.compare(d2.getConfidence(), d1.getConfidence()));

                        // 3) pick up to SAMPLE_COUNT
                        List<LLResultTypes.DetectorResult> chosen = windowHits.subList(
                                0, Math.min(SAMPLE_COUNT, windowHits.size()));

                        // 4) build lists of pixel & ground coords
                        List<double[]> pixelList  = new ArrayList<>();
                        List<double[]> groundList = new ArrayList<>();
                        for (LLResultTypes.DetectorResult d : chosen) {
                            double tx = d.getTargetXPixels();
                            double ty = d.getTargetYPixels();
                            pixelList.add(new double[]{tx, ty});

                            double[] g = multiplyMatrixAndPoint(INVERSE_HOMOGRAPHY, tx, ty);
                            groundList.add(g);

                            telemetry.addData("Sample",
                                    String.format("class=%s, conf=%.2f, px=[%.1f,%.1f], "+
                                                    "world=[%.2f,%.2f]",
                                            d.getClassName(), d.getConfidence(),
                                            tx, ty, g[0], g[1]));
                            RobotLog.d("Chosen Detector: " + d.getClassName() +
                                    " conf=" + d.getConfidence() +
                                    " pix=(" + tx + "," + ty + ")" +
                                    " ground=(" + g[0] + "," + g[1] + ")");
                        }

                        telemetry.addData("Pixels", pixelList.toString());
                        telemetry.addData("Grounds", groundList.toString());
                    }
                } else {
                    telemetry.addData("Detector", "No detector results.");
                }
            } else {
                telemetry.addData("LLResult", "No valid target detected");
            }

            telemetry.update();
            sleep(500);
        }

        RobotLog.d("LimeLightCoordinateReadings: OpMode ending.");
    }

    /**
     * Multiplies a 3×3 matrix by the homogeneous pixel point (u,v,1)
     * and returns (x/w, y/w).
     */
    private double[] multiplyMatrixAndPoint(double[][] M, double u, double v) {
        double x = M[0][0]*u + M[0][1]*v + M[0][2];
        double y = M[1][0]*u + M[1][1]*v + M[1][2];
        double w = M[2][0]*u + M[2][1]*v + M[2][2];
        return new double[]{ x/w, y/w };
    }
}
