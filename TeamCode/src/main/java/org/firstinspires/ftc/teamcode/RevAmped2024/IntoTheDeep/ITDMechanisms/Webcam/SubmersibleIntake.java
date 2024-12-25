package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierPoint;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.purepursuit.util.Range;

public class SubmersibleIntake {
    private final DelayManager delays;
    private final Follower follower;
    private Vector detectionVector;
    private RobotRevampedITD robot;
    private boolean turnLeft = false;
    private boolean avoidTurningIntoOpposingAlliance = false;
    private boolean intake = false;
    private boolean extendHslide = false;
    private boolean firstTime2 = false;
    private boolean transfer = false;
    private boolean stop = false;
    private ElapsedTime intakeTimer = new ElapsedTime();

    public SubmersibleIntake(DelayManager delays, Follower follower, RobotRevampedITD robot) {
        this.delays = delays;
        this.follower = follower;
        detectionVector = new Vector();
        this.robot = robot;
    }

    public void start(ITDWebcam.DetectionTarget detectionTarget, boolean avoidTurningIntoOpposingAlliance, boolean turnLeft) {
        detectionVector = new Vector();
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.WEBCAM_DETECTION);
        delays.add(new Delay(200, () -> {
            this.avoidTurningIntoOpposingAlliance = avoidTurningIntoOpposingAlliance;
            this.turnLeft = turnLeft;
            assert robot.limelight != null;
            robot.limelight.start(detectionTarget);

            if (avoidTurningIntoOpposingAlliance) {
                if (turnLeft) {
                    delays.add(new Delay(() -> robot.limelight.getDetectionVector().getMagnitude() >= 5 && robot.limelight.getDetectionVector().getNormalizedAngle() <= 0, () -> {
                        detectionVector = robot.limelight.getDetectionVector();
                        robot.limelight.pause();
                        delays.add(new Delay(200, this::intakeSample));
                    }));
                } else {
                    delays.add(new Delay(() -> robot.limelight.getDetectionVector().getMagnitude() >= 5 && robot.limelight.getDetectionVector().getNormalizedAngle() >= 0, () -> {
                        detectionVector = robot.limelight.getDetectionVector();
                        robot.limelight.pause();
                        delays.add(new Delay(200, this::intakeSample));
                    }));
                }
            } else {
                delays.add(new Delay(() -> robot.limelight.getDetectionVector().getMagnitude() >= 5, () -> {
                    detectionVector = robot.limelight.getDetectionVector();
                    robot.limelight.pause();
                    delays.add(new Delay(200, this::intakeSample));
                }));
            }
            transfer = false;
            stop = false;
        }));
    }

    public void start(ITDWebcam.DetectionTarget detectionTarget) {
        start(detectionTarget, false, false);
    }

    private void intakeSample() {
        Pose currentPoint = follower.getPose();
        /*
        PathChain goToSample = follower.pathBuilder()
                .addPath(new BezierLine(new Point(currentPoint), new Point(currentPoint.getX() - Math.signum(detectionVector.getNormalizedAngle()) * Math.cos(detectionVector.getNormalizedAngle()), currentPoint.getY(), Point.CARTESIAN)))
                .setConstantHeadingInterpolation(currentPoint.getHeading())
                .setPathEndTValueConstraint(0)
                .setPathEndTranslationalConstraint(0)
                .build();
        follower.followPath(goToSample, true);
         */

        if (ITDConstants.TICKS_PER_INCH > 0) {
            robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
            delays.add(new Delay(400, () -> {
                robot.hslides.runToInches(detectionVector.getMagnitude() * Math.cos(detectionVector.getNormalizedAngle()) - 3, delays);
                robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                delays.add(new Delay(600, () -> {
                    if (robot.hslides.getTargetPosition() > 100) {
                        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
                    } else {
                        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.EDGE_SAMPLES);
                    }
                    robot.intake.setPower(1f);
                    intakeTimer.reset();
                    firstTime2 = true;
                    intake = true;
                    delays.add(new Delay(600, () -> extendHslide = true));
                }));
            }));
        }
    }

    public boolean update(ElapsedTime overallTimer) {
        if (!stop) {
            if (!intake) {
                assert robot.limelight != null;
                if (!robot.limelight.periodCompleted()) {
                    robot.limelight.update(avoidTurningIntoOpposingAlliance, turnLeft);
                }
            }

            if (intake) {
                ITDColorSensor.DetectionColor color = robot.colorSensor.getColor();
                if (color == ITDColorSensor.DetectionColor.None) {
                    if (overallTimer.milliseconds() > 29000) {
                        intake = false;
                        extendHslide = false;
                        firstTime2 = false;
                        robot.intake.setPower(0);
                        transfer = true;
                    }

                    if (extendHslide) {
                        extendFurther();
                        extendHslide = false;
                        delays.add(new Delay(200, () -> extendHslide = true));
                        robot.intake.setPower(1f);
                    }

                    if (intakeTimer.milliseconds() > 1500 && firstTime2) {
                        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
                        firstTime2 = false;
                        delays.add(new Delay(500, () -> {
                            if (!stop) {
                                robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
                                intakeTimer.reset();
                                firstTime2 = true;
                            }
                        }));
                    }
                } else {
                    if (color == robot.allianceColorToDetectionColor() || color == ITDColorSensor.DetectionColor.Yellow) {
                        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
                        delays.add(new Delay(400, () -> {
                            robot.intake.setPower(-0.3f);
                        }));
                        extendHslide = false;
                        intake = false;
                        transfer = true;
                    } else {
                        robot.intakeTrapdoor.dropSample(delays, robot.intake);
                        intakeTimer.reset();
                    }
                }
            }
        }

        return transfer;
    }

    public void stop() {
        stop = true;
    }

    public void resume() {
        stop = false;
    }

    private void extendFurther() {
        int currentPos = robot.hslides.getCurrentPosition();
        currentPos = Range.clip(currentPos + 50, ITDConstants.HSLIDES_MAX - 200, ITDConstants.HSLIDES_MAX);
        robot.hslides.runToPosition(currentPos);
    }

    public Vector getDetectionVector() {
        return detectionVector;
    }
}
