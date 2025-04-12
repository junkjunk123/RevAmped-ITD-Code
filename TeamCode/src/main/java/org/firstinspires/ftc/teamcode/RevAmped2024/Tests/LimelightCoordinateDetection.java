package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDWebcamNew;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import java.util.ArrayList;
import java.util.List;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.GamepadDevices.RevAmpedGamepad;

@Config
@TeleOp(name = "Limelight coordinate detection opp", group = "Test")
public class LimelightCoordinateDetection extends LinearOpMode {
    //private Limelight3A limelight;
    private RobotRevampedITD robot;
    private RevAmpedGamepad gamepad_1;
    private Follower follower;
    private ITDWebcamNew limelight;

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
    private boolean hslidesRunning = false;

    // Parameter: allowed sample names.
    // The user can modify this list to allow only a subset of samples.
    private static List<String> ALLOWED_SAMPLE_NAMES = new ArrayList<>();

    @Override
    public void runOpMode() throws InterruptedException {
        // Retrieve the Limelight3A object from the hardware map (device name "limelight")
        delays = new DelayManager();
        robot = new RobotRevampedITD(this, delays);
        limelight = new ITDWebcamNew(hardwareMap, "limelight",telemetry);
        //limelight = hardwareMap.get(Limelight3A.class, "limelight");
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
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
        //limelight.pipelineSwitch(9);

        // Start Limelight processing
        limelight.start(ITDWebcamNew.DetectionTarget.Yellow);
        robot.hslides.hslideInit();

        RobotLog.d("LimeLightCoordinateReadings: Limelight started. Waiting for start...");
        telemetry.addData("Status", "Limelight started. Waiting for start...");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("drive",drive);
            telemetry.addData("follower",follower.getClosestPose());
            telemetry.addData("hslidesTarget",robot.hslides.getTargetPosition());
            telemetry.addData("slideLock",robot.hslideLock.getCurrentState().name());
            telemetry.addData("hslidesRunning",hslidesRunning);


            robot.update();
            limelight.update();
            follower.update();
            gamepad_1.update();
            delays.update();

            if (limelight.isActive()) {
                limelight.updateTargetSample();
            }

            telemetry.addData("hasTarget",limelight.getTargetSample() != null);
            telemetry.update();

            if (limelight.getTargetSample() != null) {
                Point targetSample = limelight.getTargetSample();
                telemetry.addData("extension",Math.max(((targetSample.getY() - 8.5) * ITDConstants.TICKS_PER_INCH), 0));
                telemetry.addData("distance (in)", targetSample.getY());
            }

            if (gamepad_1.a.isPress() && limelight.getTargetSample() != null) {
                Point targetSample = limelight.getTargetSample();
                sleep = false;
                limelight.pause();
                double targetMovement = 6.25 - targetSample.getX();
                double extension = targetSample.getY() - 8.5;

                if (Math.abs(targetMovement) > 0.5) {
                    Path goToSample = new Path(new BezierLine(new Pose(), new Pose(0, targetMovement)));

                goToSample.setConstantHeadingInterpolation(0);
                    follower.followPath(goToSample);
                } else {
                    drive = false;
                }

                robot.intakeTrapdoor.close();

                if (extension * ITDConstants.TICKS_PER_INCH >= 20) {
                    hslidesRunning = true;
                    robot.hslides.runToPosition((int) (extension * ITDConstants.TICKS_PER_INCH));
                    delays.add(new Delay(() -> robot.hslides.isDeadzoned(), () -> {
                        delays.add(new Delay(200, () -> robot.intake.setPower(1f)));
                        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES, ITDConstants.INTAKE_ARM_SNIPE);
                        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES, ITDConstants.INTAKE_TILT_SNIPE);
                    }));
                } else {
                    robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES);
                    robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES);
                    robot.intake.setPower(1f);
                }

                delays.add(new Delay(() -> robot.colorSensor.getColor() != ITDColor.DetectionColor.None, () -> {
                    robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.MIDDLE);
                    delays.add(new Delay(200, () -> robot.intake.setPower(-0.7f)));
                    delays.add(new Delay(400, () -> {
                        robot.intake.stop();
                        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
                        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
                    }));
                    robot.hslides.retract();
                }));
            }

            /*
            if (yellowSamples) {
                ALLOWED_SAMPLE_NAMES.add("yellow sample");
            } else if (blueSamples) {
                ALLOWED_SAMPLE_NAMES.add("blue sample");
            } else if (redSamples) {
                ALLOWED_SAMPLE_NAMES.add("red sample");
            }

             */

            /*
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

            /*
            if (sleep) {
                sleep(200);
            }
             */

            if (isStopRequested()) {
                limelight.pause();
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