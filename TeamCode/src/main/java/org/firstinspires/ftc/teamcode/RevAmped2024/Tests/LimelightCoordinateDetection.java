package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.Point;
import com.pedropathing.util.CustomPIDFCoefficients;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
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

@Disabled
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
    private double lateralMovement = 0;
    private boolean firstTime = true;

    // Parameter: allowed sample names.
    // The user can modify this list to allow only a subset of samples.
    private static List<String> ALLOWED_SAMPLE_NAMES = new ArrayList<>();

    @Override
    public void runOpMode() throws InterruptedException {
        // Retrieve the Limelight3A object from the hardware map (device name "limelight")
        delays = new DelayManager();
        robot = new RobotRevampedITD(this, delays);
        limelight = new ITDWebcamNew(hardwareMap, "limelight");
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

        telemetry.addData("Status", "Limelight started. Waiting for start...");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            //telemetry.addData("drive",drive);
            //telemetry.addData("follower",follower.getClosestPose());
            //telemetry.addData("hslidesTarget",robot.hslides.getTargetPosition());
            //telemetry.addData("slideLock",robot.hslideLock.getCurrentState().name());
            //telemetry.addData("hslidesRunning",hslidesRunning);
            //telemetry.addData("targetMovement",lateralMovement);

            robot.update();
            limelight.update();
            follower.update();
            gamepad_1.update();
            delays.update();

            telemetry.addData("pose",follower.getPose().getX());
            double x = follower.getPose().getX();

            if (limelight.isActive()) {
                limelight.updateTargetSample(x);
            }

            telemetry.addData("hasTarget",limelight.getTargetSample() != null);
            telemetry.addData("hslideError",robot.hslides.getError());
            telemetry.update();

            if (limelight.getTargetSample() != null) {
                Point targetSample = limelight.getTargetSample();
                telemetry.addData("extension",Math.max(((targetSample.getY() - 8.5) * ITDConstants.TICKS_PER_INCH), 0));
                telemetry.addData("distance (in)", targetSample.getY());
            }

            if (gamepad_1.a.isPress() && limelight.getTargetSample() != null) {
                Follower.useDrive = false;
                follower.setTranslationalSwitch(15);
                follower.setTranslationalPIDF(new CustomPIDFCoefficients(0.51, 0, 0.042, 0));
                follower.setSecondaryTranslationalPIDF(new CustomPIDFCoefficients(0.51, 0, 0.042, 0));
                Point targetSample = limelight.getTargetSample();
                sleep = false;
                limelight.pause();
                double targetMovement = 6 - targetSample.getX();
                lateralMovement = targetMovement;
                double extension = targetSample.getY() - 8.5;

                if (Math.abs(targetMovement) > 0.5) {
                    Path goToSample = new Path(new BezierPoint(new Pose(0, targetMovement)));
                    goToSample.setConstantHeadingInterpolation(0);
                    follower.followPath(goToSample);
                } else {
                    drive = false;
                }

                robot.intakeTrapdoor.close();

                if (extension * ITDConstants.TICKS_PER_INCH >= 20) {
                    hslidesRunning = true;
                    robot.hslides.runToPosition((int) (extension * ITDConstants.TICKS_PER_INCH));
                    delays.add(new Delay(() -> robot.hslides.isDeadzoned() && (!drive || follower.getTranslationalError().getMagnitude() < 0.5), () -> {
                        delays.add(new Delay(200, () -> robot.intake.setPower(1f)));
                        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES, ITDConstants.INTAKE_ARM_SNIPE);
                        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES, ITDConstants.INTAKE_TILT_SNIPE);
                        delays.add(new Delay(1000, () -> {
                            robot.intake.stop();
                            robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
                            robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER, ITDConstants.INTAKE_TILT_SNIPE);
                            delays.add(new Delay(500, () -> {
                                robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES, ITDConstants.INTAKE_ARM_SNIPE);
                                robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES, ITDConstants.INTAKE_TILT_SNIPE);
                                robot.intake.setPower(1f);
                                Pose current = follower.getPose();
                                follower.followPath(new Path(new BezierPoint(new Point(current.getX(), current.getY() + 1))));
                            }).setCancelation(() -> !firstTime));
                        }).setCancelation(() -> !firstTime));
                    }).setMaxTimeToRun(1000));
                } else {
                    robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES);
                    robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES);
                    robot.intake.setPower(1f);
                    delays.add(new Delay(1000, () -> {
                        robot.intake.stop();
                        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
                        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER, ITDConstants.INTAKE_TILT_SNIPE);
                        delays.add(new Delay(500, () -> {
                            robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES);
                            robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES);
                            robot.intake.setPower(1f);
                            Pose current = follower.getPose();
                            follower.followPath(new Path(new BezierPoint(new Point(current.getX(), current.getY() + 1))));
                        }).setCancelation(() -> !firstTime));
                    }).setCancelation(() -> !firstTime));
                }

                delays.add(new Delay(() -> robot.colorSensor.getColor() != ITDColor.DetectionColor.None, () -> {
                    firstTime = false;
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

            if (isStopRequested()) {
                limelight.pause();
            }
        }
    }
}