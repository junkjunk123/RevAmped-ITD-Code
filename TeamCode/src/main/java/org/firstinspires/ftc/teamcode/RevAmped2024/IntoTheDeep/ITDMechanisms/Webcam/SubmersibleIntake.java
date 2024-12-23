package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierPoint;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.purepursuit.util.Range;

public class SubmersibleIntake {
    private ITDWebcam.DetectionTarget detectionTarget;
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

    public SubmersibleIntake(DelayManager delays, Follower follower, RobotRevampedITD robot) {
        this.delays = delays;
        this.follower = follower;
        detectionVector = new Vector();
        this.robot = robot;
    }

    public void start(boolean avoidTurningIntoOpposingAlliance, boolean turnLeft) {
        this.avoidTurningIntoOpposingAlliance = avoidTurningIntoOpposingAlliance;
        this.turnLeft = turnLeft;
        robot.limelight.start(detectionTarget, 5);
        delays.add(new Delay(robot.limelight::periodCompleted, () -> {
            intake = true;
            detectionVector = robot.limelight.getDetectionVector();
            robot.limelight.pause();
        }));
        transfer = false;
        stop = false;
    }

    public void start() {
        start(false, false);
    }

    public void intakeSample() {
        Pose currentPoint = follower.getPose();
        PathChain turnToSample = follower.pathBuilder()
                .addPath(new BezierPoint(new Point(currentPoint)))
                .setConstantHeadingInterpolation(detectionVector.getTheta() + currentPoint.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        follower.followPath(turnToSample, true);

        if (ITDConstants.TICKS_PER_INCH > 0) {
            robot.hslides.runToInches(detectionVector.getMagnitude() - 50.0 / ITDConstants.TICKS_PER_INCH, delays);
            delays.add(new Delay(500, () -> {intake = true; }));
        }
    }

    public boolean update(ElapsedTime overallTimer, ElapsedTime intakeTimer) {
        if (!stop) {
            if (!intake && !robot.limelight.periodCompleted()) {
                robot.limelight.update(avoidTurningIntoOpposingAlliance, turnLeft);
            }

            if (overallTimer.milliseconds() < 29000) {
                robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                delays.add(new Delay(650, () -> {
                    robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
                    robot.intake.setPower(1f);
                }));
                extendHslide = true;
                intake = true;
                firstTime2 = true;
                intakeTimer.reset();
                delays.add(new Delay(200, () -> {
                    robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
                    intakeTimer.reset();
                }));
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
                            if (extendHslide) {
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
                            robot.intake.setPower(-0.5f);
                            transfer = true;
                        }));
                        extendHslide = false;
                        intake = false;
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
}
