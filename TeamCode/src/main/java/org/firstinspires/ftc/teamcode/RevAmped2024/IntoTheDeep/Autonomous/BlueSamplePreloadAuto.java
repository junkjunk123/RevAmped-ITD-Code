package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.ITDWebcam;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.SubmersibleIntake;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierCurve;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierPoint;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;
import org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants;

import java.util.concurrent.atomic.AtomicBoolean;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.purepursuit.util.Range;

@Config
@Autonomous(name = "BlueSamplePreloadAuto",group = "Game")
public class BlueSamplePreloadAuto extends OpMode {
    @Config
    public static class BlueSampleAutoCoordinates {
        public static int slidePos = 300;
        public static double startPoseX = 7, startPoseY = 114, startHeading = 0;
        public static double initialSpecimenScoreX = 33, initialSpecimenScoreY = 78, initialSpecimenScoreHeading = 0;
        public static double firstSampleX = 20, firstSampleY = 126, firstSampleHeading = Math.toRadians(-20.5);
        public static double firstSampleDepoX = 16.25, firstSampleDepoY = 123.75, firstSampleDepoHeading = Math.toRadians(-42);
        public static double secondSampleDepoHeading = Math.toRadians(-42);
        public static double thirdSampleIntakeX = 23, thirdSampleIntakeY = 130, thirdSampleIntakeHeading = Math.toRadians(27);
        public static double secondSampleIntakeHeading = Math.toRadians(-2);
    }

    private Follower follower;
    private DelayManager delays;
    private int pathState = 0;
    private Pose presetScorePose = new Pose(13.5, 126.5, Math.toRadians(-42));
    private PathChain presetScore, firstSampleIntake, firstSampleDepo, secondSampleIntake, secondSampleDepo, thirdSampleIntake, thirdSampleDepo, park, score, finalpark;
    private RobotRevampedITD robot;
    private Pose startPose = new Pose(BlueSampleAutoCoordinates.startPoseX, BlueSampleAutoCoordinates.startPoseY, BlueSampleAutoCoordinates.startHeading);
    private Pose firstSample = new Pose(BlueSampleAutoCoordinates.firstSampleX - 2.5, BlueSampleAutoCoordinates.firstSampleY + 3.5, BlueSampleAutoCoordinates.firstSampleHeading);
    private Pose firstSampleDepoPosition = new Pose(14.25, 127.25, Math.toRadians(-42));
    private Pose secondSampleIntakePosition = new Pose(BlueSampleAutoCoordinates.firstSampleDepoX + 2, BlueSampleAutoCoordinates.firstSampleDepoY + 4.75, BlueSampleAutoCoordinates.secondSampleIntakeHeading);
    private Pose thirdSampleIntakePosition = new Pose(21, 130.5, Math.toRadians(20));
    private Pose secondSampleDepoPosition = new Pose(16.25, 130.25, Math.toRadians(-42));
    private Pose parkPose = new Pose(59.5, 100, Math.toRadians(270));
    private Pose thirdSampleDepoPose = new Pose(15.25, 129.75, Math.toRadians(-42));
    private Pose scorePos = new Pose(14, 128.5, Math.toRadians(-42));
    private Pose finalParkPose = new Pose(58.5, 100, Math.toRadians(270));
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = true;
    public ElapsedTime overallTimer = new ElapsedTime();
    public ElapsedTime intakeTimer = new ElapsedTime();
    public SubmersibleIntake cameraIntake;
    private PathChain goToSample;

    @Override
    public void init() {
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Blue, follower);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);
        cameraIntake = new SubmersibleIntake(delays,follower, robot);

        robot.vslides.resetPosition();
        robot.hslides.resetPosition();

        buildPaths();
        follower.setStartingPose(startPose);

        robot.vslides.vslideInit();
        robot.hslides.hslideInit();
    }

    @Override
    public void init_loop() {
        follower.followPath(presetScore, true);
        firstTime = true;
    }

    public void start() {
        overallTimer.reset();
    }

    @Override
    public void loop() {
        robot.update();
        follower.update();
        delays.update();
        autonomousPathUpdate();
    }

    @Override
    public void stop() {
        AllianceColorInstance.setStartPose(follower.getPose());
        delays.clear();
        cameraIntake.stop();
    }

    public void buildPaths() {
        presetScore = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(presetScorePose))))
                .setLinearHeadingInterpolation(0, firstSampleDepoPosition.getHeading(), 0.8)
                .setPathEndTimeoutConstraint(0)
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(presetScorePose), new Point(firstSample))))
                .setLinearHeadingInterpolation(firstSampleDepoPosition.getHeading(), firstSample.getHeading(), 0.75)
                .setPathEndTimeoutConstraint(0)
                .build();
        firstSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSample), new Point(firstSampleDepoPosition))))
                .setLinearHeadingInterpolation(firstSample.getHeading(), firstSampleDepoPosition.getHeading(),0.75)
                .setPathEndTimeoutConstraint(0)
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSampleDepoPosition), new Point(secondSampleIntakePosition))))
                .setLinearHeadingInterpolation(firstSampleDepoPosition.getHeading(), secondSampleIntakePosition.getHeading(), 0.75)
                .build();
        secondSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(secondSampleIntakePosition), new Point(secondSampleDepoPosition))))
                .setLinearHeadingInterpolation(secondSampleIntakePosition.getHeading(), secondSampleDepoPosition.getHeading(), 0.75)
                .setPathEndTimeoutConstraint(0)
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(secondSampleDepoPosition), new Point(thirdSampleIntakePosition))))
                .setLinearHeadingInterpolation(secondSampleDepoPosition.getHeading(), thirdSampleIntakePosition.getHeading(), 0.75)
                .build();
        thirdSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(thirdSampleIntakePosition), new Point(thirdSampleDepoPose))))
                .setLinearHeadingInterpolation(thirdSampleIntakePosition.getHeading(), thirdSampleDepoPose.getHeading(), 0.75)
                .setPathEndTimeoutConstraint(0)
                .build();
        park = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point(thirdSampleDepoPose), new Point(parkPose.getX(), parkPose.getY() + 13, Point.CARTESIAN), new Point(parkPose))))
                .setConstantHeadingInterpolation(parkPose.getHeading())
                .setPathEndTimeoutConstraint(200)
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
        score = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point(parkPose), new Point(parkPose.getX(), parkPose.getY() + 13, Point.CARTESIAN))))
                .setConstantHeadingInterpolation(parkPose.getHeading())
                .setPathEndTimeoutConstraint(0)
                .addPath(new Path(new BezierCurve(new Point(parkPose.getX(), parkPose.getY() + 13, Point.CARTESIAN), new Point(12.25, 109, 1))))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(0)
                .addPath(new Path(new BezierCurve(new Point(12.25, 109, 1), new Point(scorePos))))
                .setConstantHeadingInterpolation(scorePos.getHeading())
                .setPathEndTimeoutConstraint(0)
                .addParametricCallback(0, () -> {robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX); robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/3*2, delays, robot.depoClaw);})
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
        finalpark = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point(scorePos), new Point(finalParkPose.getX(), finalParkPose.getY() + 13, Point.CARTESIAN), new Point(finalParkPose))))
                .addParametricCallback(0, () -> robot.hslides.hslideInit())
                .setConstantHeadingInterpolation(parkPose.getHeading())
                .setPathEndTimeoutConstraint(200)
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                if (pathJustComplete()) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(100,() -> intakeSpikeMark(ITDConstants.HSLIDES_MAX*3/4)));
                    delays.add(new Delay(() -> Math.abs(robot.vslides.getTargetPosition() - robot.vslides.getAveragedPosition()) < 20, () -> highBasketDeposition(() -> {
                        retract();
                        nextState(firstSampleIntake);
                    }, 1)));
                    firstTime = false;
                }

                break;
            case 1:
                if (pathJustComplete() && !(robot.getCycleState() == RobotRevampedITD.CycleState.HIGH_BASKET_DEPO)) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                    intakeTimer.reset();
                }

                if (firstTime1 && ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) || (intakeTimer.milliseconds() > 4000 && !firstTime))) {
                    transfer(() -> delays.add(new Delay(200, () -> nextState(firstSampleDepo))));
                    firstTime1 = false;
                }

                break;
            case 2:
                if (firstTime1) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(100,() -> intakeSpikeMark(ITDConstants.HSLIDES_MAX*3/4)));
                    firstTime1 = false;
                }

                if (pathJustComplete()) {
                    highBasketDeposition(() -> {
                        retract();
                        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
                        delays.add(new Delay(500, () -> nextState(secondSampleIntake)));
                    }, 2);
                }

                break;
            case 3:
                if ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None || (intakeTimer.milliseconds() > 4000 && !firstTime1)) && firstTime2) {
                    transfer(() -> delays.add(new Delay(200, () -> {nextState(secondSampleDepo); robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);})));
                    firstTime2 = false;
                } else if (follower.atParametricEnd() && follower.getHeadingError() <= FollowerConstants.pathEndHeadingConstraint) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    firstTime1 = false;
                    intakeTimer.reset();
                }

                break;
            case 4:
                if (pathJustComplete()) {
                    delays.add(new Delay(100, () -> intakeSpikeMark(ITDConstants.HSLIDES_MAX*3/4)));
                    highBasketDeposition(() -> {
                        retract();
                        nextState(thirdSampleIntake);
                    },3);
                    firstTime = false;
                }

                if (firstTime1) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    firstTime1 = false;
                }
                break;
            case 5:
                if ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None || (intakeTimer.milliseconds() > 4000 && !firstTime1)) && firstTime2) {
                    transfer(() -> delays.add(new Delay(200, () -> nextState(thirdSampleDepo))));
                    firstTime2 = false;
                } else if (follower.atParametricEnd() && follower.getHeadingError() <= FollowerConstants.pathEndHeadingConstraint) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    firstTime1 = false;
                    intakeTimer.reset();
                }

                break;
            case 6:
                if (pathJustComplete()) {
                    highBasketDeposition(() -> {
                        retract();
                        nextState(park);
                    },3);
                    firstTime = false;
                }

                if (firstTime1) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    firstTime1 = false;
                }
                break;
            case 7:
                intakeAtSubmersible(parkPose);

                break;
            case 8:
                if (pathJustComplete()) {
                    highBasketDeposition(() -> {
                        retract();
                        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
                        delays.add(new Delay(500, () -> nextState(finalpark)));
                    }, 4);
                }

                break;
            case 9:
                intakeAtSubmersible(finalParkPose, 750);

                break;
        }
    }

    private void intakeAtSubmersible(Pose pose, double millis) {
        if (pathJustComplete() && overallTimer.milliseconds() < 29000) {
            cameraIntake.blindIntake(millis);
            firstTime2 = false;
        }

        boolean transfer = cameraIntake.update(overallTimer);

        telemetry.addData("transfer",transfer);
        telemetry.addData("color", robot.colorSensor.getColor().name());
        telemetry.addData("firstTime1",firstTime1);
        telemetry.addData("rightcolor",robot.colorSensor.getColor() == robot.allianceColorToDetectionColor() || robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.Yellow);
        if (cameraIntake.update(overallTimer) && firstTime1) {
            cameraIntake.stop();
            transfer(() -> {
                if (overallTimer.milliseconds() < 28000) {
                    nextState(score, 8);
                }
            });
            firstTime1 = false;
            firstTime2 = true;
        }
    }

    private void intakeAtSubmersible(Pose pose) {
        intakeAtSubmersible(pose, 400);
    }

    private void extendFurther() {
        int currentPos = robot.hslides.getCurrentPosition();
        currentPos = Range.clip(currentPos + 50, ITDConstants.HSLIDES_MAX - 200, ITDConstants.HSLIDES_MAX);
        robot.hslides.runToPosition(currentPos);
    }

    private void intakeSample() {
        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX, delays);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        robot.intake.setPower(1f);
    }

    private void intakeSampleLess() {
        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX-100, delays);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        //robot.intake.setPower(1f);
    }

    private void intakeSpikeMark(int pos) {
        robot.hslides.runToPosition(pos, delays);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
    }

    private void transfer(Runnable action) {
        robot.depoClaw.open();
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        delays.add(new Delay(200,() -> robot.hslides.retract(() -> {
            delays.add(new Delay(100, () -> robot.intake.setPower(0f)));
            delays.add(new Delay(250, () -> {
                robot.depoClaw.looseClose();
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                action.run();
            }));
        })));
    }

    private void transfer(Runnable action, PathChain turnFirst) {
        follower.followPath(turnFirst, true);
        AtomicBoolean run = new AtomicBoolean(false);
        delays.add(new Delay(750, () -> run.set(true)));
        delays.add(new Delay(() -> !follower.isBusy() || run.get(), () -> {
            robot.depoClaw.open();
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
            robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
            delays.add(new Delay(200,() -> robot.hslides.retract(() -> {
                delays.add(new Delay(100, () -> robot.intake.setPower(0f)));
                delays.add(new Delay(250, () -> {
                    robot.depoClaw.looseClose();
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    action.run();
                }));
            })));
        }));
    }

    private void highBasketDeposition(Runnable action, int cycle) {
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);

        if (robot.vslides.getTargetPosition() == 0) {
            robot.vslides.runToPosition(ITDConstants.VSLIDE_HIGH_BASKET);
        }

        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN - 100, () -> {
            robot.depoClaw.close();
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET, ITDConstants.DEPO_TILT_BASKET_AUTO);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.BASKET_DEPO);
            delays.add(new Delay(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_HIGH_BASKET) < 20, () -> {
                delays.add(new Delay(100, () -> {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.BASKET);
                    if (cycle == 1) {
                        delays.add(new Delay(300, () -> {
                            robot.depoClaw.open();
                            delays.add(new Delay(100, action));
                        }));
                    } else if (cycle == 2) {
                        delays.add(new Delay(250, () -> {
                            robot.depoClaw.open();
                            delays.add(new Delay(100, action));
                        }));
                    } else if (cycle == 3 || cycle == 4) {
                        delays.add(new Delay(450, () -> {
                            robot.depoClaw.open();
                            delays.add(new Delay(100, action));
                        }));
                    }
                }));
            }));
        }));
    }

    private void retract() {
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.depoClaw.close();

        delays.add(new Delay(180, () -> {
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
            delays.add(new Delay(200, () -> robot.vslides.retract()));
            if (!(robot.intakeFlipper.getCurrentState() == IntakeFlipperServo.IntakeFlipperState.INTAKE)) {
                robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
            } else {
                robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
            }
        }));
    }

    private void nextState(PathChain pathChain) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState++;
        firstTime = true;
        firstTime2 = true;
    }

    private void nextState(PathChain pathChain, int state) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState = state;
        firstTime = true;
        firstTime2 = true;
    }

    private void nextState() {
        firstTime1 = true;
        pathState++;
        firstTime = true;
        firstTime2 = true;
    }

    private boolean pathJustComplete() {
        boolean result = !follower.isBusy() && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }
}
