package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.GamepadDevices.RevAmpedGamepad;

@Config
@TeleOp(name = "Limelight coordinate detection opp", group = "Test")
public class LimelightCoordinateDetection extends LinearOpMode {
    private Limelight3A limelight;
    private RobotRevampedITD robot;
    private RevAmpedGamepad gamepad_1;
    private Follower follower;

    // Inverse Homography matrix expressed as a 2D list (image -> ground).
    private static final double[][] INVERSE_HOMOGRAPHY = {
            { 9.37861834e-03,  4.65762465e-03, -1.82151145e+00 },
            { 4.10463878e-04, -5.28115576e-03,  5.91028637e+00 },
            { -1.65781764e-05,  7.08528133e-04,  2.20466197e-01 }
    };

    // New parameters for prioritizing samples:
    private static final int SAMPLE_COUNT = 3;               // Number of samples to prioritize (parameterizable)
    private static final double CONFIDENCE_THRESHOLD = 0.3;    // Confidence threshold (30%)

    // Define sweet zone boundaries (in pixel values).
    // Adjust these values based on your camera's resolution and field-of-view.
    private static final double SWEET_ZONE_MIN_X = 100.0;
    private static final double SWEET_ZONE_MAX_X = 540.0;
    private static final double SWEET_ZONE_MIN_Y = 50.0;
    private static final double SWEET_ZONE_MAX_Y = 430.0;

    public static boolean yellowSamples = true;
    public static boolean blueSamples = false;
    public static boolean redSamples = false;
    public DelayManager delays;
    private boolean sleep = true;
    private boolean drive = true;

    // Parameter: allowed sample names.
    // The user can modify this list to allow only a subset of samples.
    private static List<String> ALLOWED_SAMPLE_NAMES = new ArrayList<>();

    @Override
    public void runOpMode() throws InterruptedException {
        // Retrieve the Limelight3A object from the hardware map (device name "limelight")
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        delays = new DelayManager();
        robot = new RobotRevampedITD(this, delays);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.MIDDLE, ITDConstants.INTAKE_ARM_LIMELIGHT_DETECTION);
        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.MIDDLE, ITDConstants.INTAKE_TILT_LIMELIGHT_DETECTION);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        follower.setStartingPose(new Pose());

        if (yellowSamples) {
            ALLOWED_SAMPLE_NAMES.add("yellow sample");
        } else if (blueSamples) {
            ALLOWED_SAMPLE_NAMES.add("blue sample");
        } else if (redSamples) {
            ALLOWED_SAMPLE_NAMES.add("red sample");
        }

        telemetry.setMsTransmissionInterval(11);

        // Optionally select the desired pipeline (here pipeline 9 is chosen)
        limelight.pipelineSwitch(9);

        // Start Limelight processing
        limelight.start();
        robot.hslides.hslideInit();

        RobotLog.d("LimeLightCoordinateReadings: Limelight started. Waiting for start...");
        telemetry.addData("Status", "Limelight started. Waiting for start...");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            robot.update();
            follower.update();
            gamepad_1.update();
            delays.update();
            telemetry.addData("target",robot.hslides.getTargetPosition());
            telemetry.addData("current",robot.hslides.getCurrentPosition());

            if (yellowSamples) {
                ALLOWED_SAMPLE_NAMES.add("yellow sample");
            } else if (blueSamples) {
                ALLOWED_SAMPLE_NAMES.add("blue sample");
            } else if (redSamples) {
                ALLOWED_SAMPLE_NAMES.add("red sample");
            }

            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                telemetry.addData("LLResult", "----- Valid LLResult Received -----");
                RobotLog.d("LLResult: Valid target detected.");

                List<LLResultTypes.DetectorResult> detectors = result.getDetectorResults();
                if (detectors != null && !detectors.isEmpty()) {

                    // Step 0: Filter detectors by allowed sample names.
                    // The filtering occurs before any other selection/sorting.
                    List<LLResultTypes.DetectorResult> allowedDetectors = new ArrayList<>();
                    for (LLResultTypes.DetectorResult detector : detectors) {
                        String sampleName = detector.getClassName();
                        // Convert to lower case to allow case-insensitive matching.
                        if (ALLOWED_SAMPLE_NAMES.contains(sampleName.toLowerCase(Locale.ROOT))) {
                            allowedDetectors.add(detector);
                        }
                    }

                    // Step 1: Find detectors within the sweet zone with confidence > threshold.
                    List<LLResultTypes.DetectorResult> sweetZoneSamples = new ArrayList<>();
                    for (LLResultTypes.DetectorResult detector : allowedDetectors) {
                        double txp = detector.getTargetXPixels();
                        double typ = detector.getTargetYPixels();
                        if (txp >= SWEET_ZONE_MIN_X && txp <= SWEET_ZONE_MAX_X &&
                                typ >= SWEET_ZONE_MIN_Y && typ <= SWEET_ZONE_MAX_Y &&
                                detector.getConfidence() > CONFIDENCE_THRESHOLD) {
                            sweetZoneSamples.add(detector);
                        }
                    }

                    // Sort the sweet zone samples by descending confidence.
                    sweetZoneSamples.sort((d1, d2) -> Double.compare(d2.getConfidence(), d1.getConfidence()));

                    // Create a list to hold the chosen samples.
                    List<LLResultTypes.DetectorResult> chosenSamples = new ArrayList<>();

                    // If there are enough sweet zone samples, pick the top ones.
                    if (sweetZoneSamples.size() >= SAMPLE_COUNT) {
                        chosenSamples.addAll(sweetZoneSamples.subList(0, SAMPLE_COUNT));
                    } else {
                        // Add all sweet zone samples.
                        chosenSamples.addAll(sweetZoneSamples);

                        // Step 2: Sort all allowed detectors by descending confidence.
                        allowedDetectors.sort((d1, d2) -> Double.compare(d2.getConfidence(), d1.getConfidence()));

                        // Append the highest confidence samples until we have SAMPLE_COUNT items.
                        for (LLResultTypes.DetectorResult detector : allowedDetectors) {
                            if (chosenSamples.size() >= SAMPLE_COUNT) {
                                break;
                            }
                            if (!chosenSamples.contains(detector)) {
                                chosenSamples.add(detector);
                            }
                        }
                    }

                    // Build a list of pixel coordinate pairs and a list of ground coordinate pairs.
                    List<double[]> pixelCoordinatesList = new ArrayList<>();
                    List<double[]> groundCoordinatesList = new ArrayList<>();

                    for (LLResultTypes.DetectorResult sample : chosenSamples) {
                        double txp = sample.getTargetXPixels();
                        double typ = sample.getTargetYPixels();
                        pixelCoordinatesList.add(new double[]{txp, typ});

                        // Convert pixel coordinates to ground coordinates using the inverse homography matrix.
                        double[] groundCoords = multiplyMatrixAndPoint(INVERSE_HOMOGRAPHY, txp, typ);
                        groundCoordinatesList.add(groundCoords);

                        String logMsg = "Chosen Detector - Class: " + sample.getClassName() +
//                                ", Confidence: " + sample.getConfidence() +
//                                ", txp: " + txp +
//                                ", typ: " + typ +
                                ", GroundX (in): " + groundCoords[0] +
                                ", GroundY (in): " + groundCoords[1];
                        telemetry.addData("Chosen Detector", logMsg);
                        RobotLog.d(logMsg);
                    }

                    if (gamepad_1.a.isPress() && !groundCoordinatesList.isEmpty()) {
                        sleep = false;

                        PathChain goToSample;
                        if (groundCoordinatesList.get(0)[0] + 6.25 < 0.5) {
                            goToSample = follower.pathBuilder()
                                    .addPath(new BezierPoint(new Point(0, -groundCoordinatesList.get(0)[0] + 6.25)))
                                    .setConstantHeadingInterpolation(0)
                                    .build();

                            //robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES);
                            //robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES);
                            follower.followPath(goToSample, true);
                        } else {
                            drive = false;
                        }

                        robot.intakeTrapdoor.close();
                        robot.hslides.runToPosition((int) ((groundCoordinatesList.get(0)[1] - 7) * ITDConstants.TICKS_PER_INCH));
                        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES);

                        delays.add(new Delay(() -> robot.hslides.isDeadzoned() && (Math.abs(-groundCoordinatesList.get(0)[0] + 6.25 - follower.getPose().getY()) < 1 || !drive), () -> {
                            delays.add(new Delay(200, () -> robot.intake.setPower(1f)));
                            robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES, ITDConstants.INTAKE_ARM_SNIPE);
                        }));

                        delays.add(new Delay(() -> robot.colorSensor.getColor() != ITDColor.DetectionColor.None, () -> {
                            robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
                            robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
                            robot.hslides.retract();
                        }));
                    }

                    if (!groundCoordinatesList.isEmpty()) {
                        telemetry.addData("y", (int) ((groundCoordinatesList.get(0)[1] - 1) * ITDConstants.TICKS_PER_INCH));
                        telemetry.addData("translation",groundCoordinatesList.get(0)[0] - 6.25);
                    }

                    // Output the ground coordinate list via telemetry.
                    telemetry.addData("Ground Coord List", groundCoordinatesList.toString());
                } else {
                    telemetry.addData("Detector", "No detector results.");
                    RobotLog.d("No Detector results.");
                }
            } else {
                telemetry.addData("LLResult", "No valid target detected");
                RobotLog.d("LLResult: No valid target detected.");
            }
            telemetry.update();

            follower.holdPoint(new BezierPoint(new Pose(10,10)),Math.toRadians(10));

            Path move = new Path(new BezierCurve(new Pose(0,0), new Pose(1,1), new Pose(2,2)));
            move.setConstantHeadingInterpolation(Math.toRadians(0));
            follower.followPath(move);

            follower.followPath(follower.pathBuilder()
                    .addPath(new BezierCurve(new Pose(0,0), new Pose(1,1), new Pose(2,2)))
                    .setConstantHeadingInterpolation(0)
                    .build()
            );

            if (sleep) {
                sleep(200);
            }
        }
        RobotLog.d("LimeLightCoordinateReadings: OpMode ending.");
    }

    /**
     * Multiplies a 3x3 matrix with a 3x1 point (in homogeneous coordinates).
     * The input point is (u, v) with an implicit 1.
     *
     * @param matrix A 3x3 matrix.
     * @param u      The x-coordinate in pixels.
     * @param v      The y-coordinate in pixels.
     * @return A double array where index 0 is the ground x-coordinate (in inches)
     *         and index 1 is the ground y-coordinate (in inches).
     */
    private double[] multiplyMatrixAndPoint(double[][] matrix, double u, double v) {
        double x = matrix[0][0] * u + matrix[0][1] * v + matrix[0][2];
        double y = matrix[1][0] * u + matrix[1][1] * v + matrix[1][2];
        double w = matrix[2][0] * u + matrix[2][1] * v + matrix[2][2];
        return new double[]{ x / w, y / w };
    }
}