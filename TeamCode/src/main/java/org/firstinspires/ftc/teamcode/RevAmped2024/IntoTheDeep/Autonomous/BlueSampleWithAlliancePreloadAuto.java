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
@Autonomous(name = "BlueSampleWithAlliancePreloadAuto",group = "Game")
public class BlueSampleWithAlliancePreloadAuto extends OpMode {
    @Config
    public static class BlueSampleAutoCoordinates {
        public static int slidePos = 300;
        public static double startPoseX = 7, startPoseY = 91.1, startHeading = 0;
        public static double initialSpecimenScoreX = 33, initialSpecimenScoreY = 78, initialSpecimenScoreHeading = 0;
        public static double firstSampleX = 18.5, firstSampleY = 126, firstSampleHeading = Math.toRadians(-12);
        public static double firstSampleDepoX = 19.25, firstSampleDepoY = 124, firstSampleDepoHeading = Math.toRadians(-42);
        public static double secondSampleDepoHeading = Math.toRadians(-45);
        public static double thirdSampleIntakeX = 23, thirdSampleIntakeY = 130, thirdSampleIntakeHeading = Math.toRadians(27);
        public static double secondSampleIntakeHeading = Math.toRadians(-5);
    }

    private Follower follower;
    private DelayManager delays;
    private int pathState = -2;
    private PathChain initialSpecimenScore, presetIntake, presetScore, firstSampleIntake, firstSampleDepo, secondSampleIntake, secondSampleDepo, thirdSampleIntake, thirdSampleDepo, park, score, finalpark;
    private RobotRevampedITD robot;
    private Pose startPose = new Pose(BlueSampleAutoCoordinates.startPoseX, BlueSampleAutoCoordinates.startPoseY, BlueSampleAutoCoordinates.startHeading);
    private Pose initialSpecimenDeposition = new Pose(BlueSampleAutoCoordinates.initialSpecimenScoreX - 1, BlueSampleAutoCoordinates.initialSpecimenScoreY + 1, BlueSampleAutoCoordinates.initialSpecimenScoreHeading);
    private Pose firstSample = new Pose(BlueSampleAutoCoordinates.firstSampleX - 0.25, BlueSampleAutoCoordinates.firstSampleY + 2.5, BlueSampleAutoCoordinates.firstSampleHeading);
    private Pose firstSampleDepoPosition = new Pose(BlueSampleAutoCoordinates.firstSampleDepoX - 3, BlueSampleAutoCoordinates.firstSampleDepoY + 2.75, BlueSampleAutoCoordinates.firstSampleDepoHeading);
    private Pose secondSampleIntakePosition = new Pose(BlueSampleAutoCoordinates.firstSampleDepoX - 1.25, BlueSampleAutoCoordinates.firstSampleDepoY + 4.75, BlueSampleAutoCoordinates.secondSampleIntakeHeading);
    private Pose thirdSampleIntakePosition = new Pose(BlueSampleAutoCoordinates.thirdSampleIntakeX - 2.5, BlueSampleAutoCoordinates.thirdSampleIntakeY, BlueSampleAutoCoordinates.thirdSampleIntakeHeading);
    private Pose secondSampleDepoPosition = new Pose(BlueSampleAutoCoordinates.firstSampleDepoX - 2, BlueSampleAutoCoordinates.firstSampleDepoY + 5, BlueSampleAutoCoordinates.firstSampleDepoHeading);
    private Pose parkPose = new Pose(58.75, 105, Math.toRadians(270));
    private Pose thirdSampleDepoPose = new Pose(firstSampleDepoPosition.getX() + 0.3, firstSampleDepoPosition.getY() + 0.7, firstSampleDepoPosition.getHeading());
    private Pose scorePos = new Pose(thirdSampleDepoPose.getX() - 1, thirdSampleDepoPose.getY() + 1, thirdSampleDepoPose.getHeading());
    private Pose presetIntakePosition = new Pose(14, 93.75, Math.toRadians(-113));
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = true;
    private boolean extendHslide = false;
    private boolean intake = false;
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
        follower.followPath(initialSpecimenScore, true, 1.0, true, 0.85);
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
    }

    public void buildPaths() {
        initialSpecimenScore = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(initialSpecimenDeposition))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
                .build();
        presetIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(initialSpecimenDeposition), new Point(presetIntakePosition))))
                .setConstantHeadingInterpolation(presetIntakePosition.getHeading())
                .setPathEndTimeoutConstraint(0)
                .addParametricCallback(0.5, () -> {intakeSampleLess(); robot.intake.setPower(1f); intakeTimer.reset();})
                .build();
        presetScore = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(presetIntakePosition), new Point(firstSampleDepoPosition.getX() + 0.5, firstSampleDepoPosition.getY() - 0.5, Point.CARTESIAN))))
                .setConstantHeadingInterpolation(firstSampleDepoPosition.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSampleDepoPosition), new Point(firstSample))))
                .setConstantHeadingInterpolation(firstSample.getHeading())
                .build();
        firstSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSample), new Point(firstSampleDepoPosition.getX() - 0.5, firstSampleDepoPosition.getY() + 0.5, Point.CARTESIAN))))
                .setZeroPowerAccelerationMultiplier(4)
                .setConstantHeadingInterpolation(BlueSampleAutoCoordinates.firstSampleDepoHeading)
                .setPathEndTimeoutConstraint(0)
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSampleDepoPosition), new Point(secondSampleIntakePosition))))
                .setConstantHeadingInterpolation(secondSampleIntakePosition.getHeading())
                .build();
        secondSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(secondSampleIntakePosition), new Point(secondSampleDepoPosition))))
                .setZeroPowerAccelerationMultiplier(4)
                .setConstantHeadingInterpolation(firstSampleDepoPosition.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(secondSampleDepoPosition), new Point(thirdSampleIntakePosition))))
                .setConstantHeadingInterpolation(thirdSampleIntakePosition.getHeading())
                .build();
        thirdSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(thirdSampleIntakePosition), new Point(thirdSampleDepoPose))))
                .setZeroPowerAccelerationMultiplier(4)
                .setConstantHeadingInterpolation(firstSampleDepoPosition.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        park = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point(thirdSampleDepoPose), new Point(parkPose.getX(), parkPose.getY() + 5, Point.CARTESIAN), new Point(parkPose))))
                .setConstantHeadingInterpolation(parkPose.getHeading())
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
        score = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point (parkPose), new Point(parkPose.getX(), parkPose.getY() + 5, Point.CARTESIAN), new Point(scorePos))))
                .setConstantHeadingInterpolation(scorePos.getHeading())
                .setZeroPowerAccelerationMultiplier(4)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
        finalpark = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point(scorePos), new Point(parkPose.getX(), parkPose.getY() + 5, Point.CARTESIAN), new Point(parkPose))))
                .setConstantHeadingInterpolation(parkPose.getHeading())
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case -2:
                if (firstTime) {
                    rungDeposition();
                }

                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_INITIAL);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, ITDConstants.VHSLIDE_AUTO_RUNG_DEPO);
                    robot.vslides.runToPosition(200);
                    delays.add(new Delay(300, () -> {robot.depoClaw.open();}));
                    delays.add(new Delay(300, () -> {
                        nextState(presetIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        delays.add(new Delay(200, this::collapseFromRungDeposit));
                    }));
                }

                break;
            case -1:
                if (firstTime1 && robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None) {
                    nextState(presetScore);
                    transfer();
                    firstTime1 = false;
                }

                break;
            case 0:
                if (pathJustComplete()) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(100, this::intakeSampleLess));
                    delays.add(new Delay(() -> Math.abs(robot.vslides.getTargetPosition() - robot.vslides.getAveragedPosition()) < 20, () -> highBasketDeposition(() -> {
                        retract();
                        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
                        nextState(firstSampleIntake);
                    }, 1)));
                    firstTime = false;
                }

                break;
            case 1:
                if (pathJustComplete()) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPosition(robot.hslides.getTargetPosition() + 100);
                    robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                    intakeTimer.reset();
                }

                if (firstTime1 && ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) || (intakeTimer.milliseconds() > 4000 && !firstTime))) {
                    transfer(() -> delays.add(new Delay(200, () -> nextState(firstSampleDepo))));
                    firstTime1 = false;
                }

                break;
            case 2:
                if (follower.isBusy() && firstTime) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(100,this::intakeSampleLess));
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
                if ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None || (intakeTimer.milliseconds() > 4000 && !firstTime1)) && firstTime ) {
                    transfer(() -> delays.add(new Delay(200, () -> nextState(secondSampleDepo))));
                    firstTime = false;
                } else if (firstTime1) {
                    robot.intake.setPower(1f);
                    firstTime1 = false;
                    intakeTimer.reset();
                }

                break;
            case 4:
                if (firstTime) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(100, this::intakeSampleLess));
                    delays.add(new Delay(() -> Math.abs(robot.vslides.getTargetPosition() - robot.vslides.getAveragedPosition()) < 20, () -> highBasketDeposition(() -> {
                        retract();
                        nextState(thirdSampleIntake);
                    },3)));
                    firstTime = false;
                }
                break;
            case 5:
                if ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None || (intakeTimer.milliseconds() > 4000 && !firstTime1)) && firstTime) {
                    transfer(() -> delays.add(new Delay(200, () -> nextState(thirdSampleDepo))));
                    firstTime = false;
                } else if (firstTime1) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    firstTime1 = false;
                    intakeTimer.reset();
                }

                break;
            case 6:
                if (firstTime) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(() -> Math.abs(robot.vslides.getTargetPosition() - robot.vslides.getAveragedPosition()) < 20, () -> highBasketDeposition(() -> {
                        retract();
                        nextState(park);
                    }, 4)));
                    firstTime = false;
                }
                break;
            case 7:
                if (pathJustComplete() && overallTimer.milliseconds() < 29000) {
                    cameraIntake.start(ITDWebcam.DetectionTarget.BlueAndYellow,true, false);
                    firstTime2 = false;
                }

                if (!firstTime2) {
                    if (cameraIntake.update(overallTimer) && firstTime1) {
                        cameraIntake.stop();
                        transfer(() -> {
                            if (overallTimer.milliseconds() < 28000) {
                                nextState(score);
                            }
                        }, follower.pathBuilder()
                                .addPath(new BezierPoint(new Point(parkPose)))
                                .setConstantHeadingInterpolation(-Math.PI/2)
                                .setPathEndHeadingConstraint(0.015)
                                .setPathEndTimeoutConstraint(10000)
                                .build());

                        firstTime1 = false;
                    } else if (firstTime1) {
                        assert robot.limelight != null;
                        delays.add(new Delay(() -> robot.hslides.getPower() != 0, () -> {
                            Vector detectionVector = cameraIntake.getDetectionVector();
                            goToSample = follower.pathBuilder()
                                    .addPath(new BezierLine(new Point(parkPose), new Point(parkPose)))
                                    .setConstantHeadingInterpolation(parkPose.getHeading() - (1 + 12 * detectionVector.getTheta()) * detectionVector.getTheta())
                                    .setPathEndTValueConstraint(1)
                                    .setPathEndTranslationalConstraint(0)
                                    .setPathEndHeadingConstraint(0)
                                    .build();
                            follower.followPath(goToSample, 6, false);
                        }));
                    }
                }

                break;
            case 8:
                if (pathJustComplete()) {
                    highBasketDeposition(() -> {
                        retract();
                        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
                        delays.add(new Delay(500, () -> nextState(finalpark, 7)));
                    }, 5);
                }

                break;
        }
    }

    private void rungDeposition() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
        robot.vslides.runToPosition(BlueSampleAuto.BlueSampleAutoCoordinates.slidePos);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.AUTO_RUNG_ARM_FINAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_FINAL);
    }

    private void collapseFromRungDeposit() {
        robot.vslides.retract();
        robot.depoClaw.close();
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
    }

    private void extendFurther() {
        int currentPos = robot.hslides.getCurrentPosition();
        currentPos = Range.clip(currentPos + 50, ITDConstants.HSLIDES_MAX - 200, ITDConstants.HSLIDES_MAX);
        robot.hslides.runToPosition(currentPos);
    }

    private void intakeSample() {
        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX, delays, robot.depoClaw);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        robot.intake.setPower(1f);
    }

    private void intakeSampleLess() {
        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX-100, delays, robot.depoClaw);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        //robot.intake.setPower(1f);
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

    private void transfer() {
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
        robot.vslides.runToPosition(ITDConstants.VSLIDE_HIGH_BASKET);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN - 100, () -> {
            robot.depoClaw.close();
            double delay = 0;
            if (cycle == 5) {
                delay = 500;
            }

            delays.add(new Delay(delay, () -> {
                robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
                robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET, ITDConstants.DEPO_TILT_BASKET_AUTO);
                robot.VHSlide.setCurrentState(VHSlides.MGNState.BASKET_DEPO);
                delays.add(new Delay(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_HIGH_BASKET) < 25, () -> {
                    delays.add(new Delay(300, () -> robot.depoWrist.setCurrentState(DepoWristServo.WristState.BASKET)));
                    if (cycle == 1) {
                        delays.add(new Delay(500, () -> {
                            robot.depoClaw.open();
                            delays.add(new Delay(300, action));
                        }));
                    } else if (cycle == 2 || cycle == 3) {
                        delays.add(new Delay(560, () -> {
                            robot.depoClaw.open();
                            delays.add(new Delay(300, action));
                        }));
                    } else if (cycle == 4) {
                        delays.add(new Delay(575, () -> {
                            robot.depoClaw.open();
                            delays.add(new Delay(300, action));
                        }));
                    } else if (cycle == 5) {
                        delays.add(new Delay(525, () -> {
                            robot.depoClaw.open();
                            delays.add(new Delay(600, action));
                        }));
                    }
                }));
            }));
        }));
    }

    private void retract() {
        robot.depoClaw.close();
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
        delays.add(new Delay(200, () -> robot.vslides.retract()));
        if (!(robot.intakeFlipper.getCurrentState() == IntakeFlipperServo.IntakeFlipperState.INTAKE)) {
            robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
        } else {
            robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        }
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

    private void nextState(PathChain pathChain, double maxPower) {
        firstTime1 = true;
        follower.followPath(pathChain, true, maxPower);
        pathState++;
        firstTime = true;
        firstTime2 = true;
    }

    private void nextState(PathChain pathChain, double maxPower, double minPower) {
        firstTime1 = true;
        follower.followPath(pathChain, true, maxPower, true, minPower);
        pathState++;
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
