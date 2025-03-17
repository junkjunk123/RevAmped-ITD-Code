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
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.SubmersibleIntake;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierCurve;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;
import org.firstinspires.ftc.teamcode.pedroPathing.tuning.FollowerConstants;

import java.util.concurrent.atomic.AtomicBoolean;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

@Config
@Autonomous(name = "BlueSamplePreloadAuto",group = "Game")
public class BlueSamplePreloadAuto extends OpMode {
    @Config
    public static class BlueSampleAutoCoordinates {
        public static int slidePos = 300;
        public static double startPoseX = 7, startPoseY = 114, startHeading = 0;
        public static double initialSpecimenScoreX = 33, initialSpecimenScoreY = 78, initialSpecimenScoreHeading = 0;
        public static double firstSampleX = 20, firstSampleY = 126, firstSampleHeading = Math.toRadians(-24.5);
        public static double firstSampleDepoX = 16.25, firstSampleDepoY = 123.75, firstSampleDepoHeading = Math.toRadians(-42);
        public static double secondSampleDepoHeading = Math.toRadians(-42);
        public static double thirdSampleIntakeX = 23, thirdSampleIntakeY = 130, thirdSampleIntakeHeading = Math.toRadians(27);
        public static double secondSampleIntakeHeading = Math.toRadians(-4);
    }

    private Follower follower;
    private DelayManager delays;
    private int pathState = 0;
    private Pose presetScorePose = new Pose(14.75, 123.75, Math.toRadians(-42));
    private PathChain presetScore, firstSampleIntake, firstSampleDepo, secondSampleIntake, secondSampleDepo, thirdSampleIntake, thirdSampleDepo, park, score, finalpark, victoryLap, intakeRetrial;
    private RobotRevampedITD robot;
    private Pose startPose = new Pose(BlueSampleAutoCoordinates.startPoseX, BlueSampleAutoCoordinates.startPoseY, BlueSampleAutoCoordinates.startHeading);
    private Pose firstSample = new Pose(BlueSampleAutoCoordinates.firstSampleX - 2.5, BlueSampleAutoCoordinates.firstSampleY + 3.5, BlueSampleAutoCoordinates.firstSampleHeading);
    private Pose firstSampleDepoPosition = new Pose(16.75, 129.5, Math.toRadians(-42));
    private Pose secondSampleIntakePosition = new Pose(18.25, 128.25, Math.toRadians(-2));
    private Pose thirdSampleIntakePosition = new Pose(20, 130.5, Math.toRadians(20));
    private Pose secondSampleDepoPosition = new Pose(17.25, 128.25, Math.toRadians(-42));
    private Pose parkPose = new Pose(59.5, 100, Math.toRadians(270));
    private Pose thirdSampleDepoPose = new Pose(20, 131.25, Math.toRadians(-42));
    private Pose scorePos = new Pose(18.5, 126.25, Math.toRadians(-42));
    private Pose finalParkPose = new Pose(58.5, 100, Math.toRadians(270));
    private Pose victoryLapPose = new Pose(57.5, 100, Math.toRadians(270));
    private Pose intakeRetrialPose = new Pose(62.5, 100, Math.toRadians(270));
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = true;
    public ElapsedTime overallTimer = new ElapsedTime();
    public ElapsedTime intakeTimer = new ElapsedTime();
    public SubmersibleIntake cameraIntake;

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
        robot.limelight.webcam.close();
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
        try {
            AllianceColorInstance.setStartPose(follower.getPose());
            delays.clear();
            robot.vslides.stop();
            robot.close();
        } catch (Exception e) {}
    }

    public void buildPaths() {
        presetScore = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(presetScorePose))))
                .setLinearHeadingInterpolation(0, firstSampleDepoPosition.getHeading(), 0.8)
                .setPathEndTimeoutConstraint(0)
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(presetScorePose), new Point(firstSample))))
                .setLinearHeadingInterpolation(firstSampleDepoPosition.getHeading(), firstSample.getHeading(), 0.5)
                .setPathEndTimeoutConstraint(0)
                .build();
        firstSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSample), new Point(firstSampleDepoPosition))))
                .setConstantHeadingInterpolation(firstSampleDepoPosition.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSampleDepoPosition), new Point(secondSampleIntakePosition))))
                .setConstantHeadingInterpolation(secondSampleIntakePosition.getHeading())
                .build();
        secondSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(secondSampleIntakePosition), new Point(secondSampleDepoPosition))))
                .setLinearHeadingInterpolation(secondSampleIntakePosition.getHeading(), secondSampleDepoPosition.getHeading(), 0.5)
                .setPathEndTimeoutConstraint(0)
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(secondSampleDepoPosition), new Point(thirdSampleIntakePosition))))
                .setLinearHeadingInterpolation(secondSampleDepoPosition.getHeading(), thirdSampleIntakePosition.getHeading(), 0.5)
                .build();
        thirdSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(thirdSampleIntakePosition), new Point(thirdSampleDepoPose))))
                .setLinearHeadingInterpolation(thirdSampleIntakePosition.getHeading(), thirdSampleDepoPose.getHeading(), 0.5)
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
                .addPath(new Path(new BezierCurve(new Point(parkPose), new Point(parkPose.getX() - 12, parkPose.getY() + 12, Point.CARTESIAN))))
                .setConstantHeadingInterpolation(scorePos.getHeading())
                .setPathEndTimeoutConstraint(0)
                .addPath(new Path(new BezierCurve(new Point(parkPose.getX() - 12, parkPose.getY() + 12, Point.CARTESIAN), new Point(scorePos))))
                .setConstantHeadingInterpolation(scorePos.getHeading())
                .setPathEndTimeoutConstraint(200)
                .addParametricCallback(0, () -> {basketCycleDepo(); delays.add(new Delay(500, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/3*2, delays)));})
                .build();
        finalpark = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point(scorePos), new Point(finalParkPose.getX(), finalParkPose.getY() + 13, Point.CARTESIAN), new Point(finalParkPose))))
                .addParametricCallback(0, () -> robot.hslides.hslideInit())
                .setConstantHeadingInterpolation(parkPose.getHeading())
                .setPathEndTimeoutConstraint(200)
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
        victoryLap = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point(scorePos), new Point(victoryLapPose.getX(), victoryLapPose.getY() + 13, Point.CARTESIAN), new Point(victoryLapPose))))
                .setConstantHeadingInterpolation(victoryLapPose.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        intakeRetrial = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(parkPose), new Point(intakeRetrialPose))))
                .setConstantHeadingInterpolation(intakeRetrialPose.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                if (pathJustComplete()) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDES_MAX_AUTO);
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

                if (firstTime1 && ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE))) {
                    transferPreset(() -> delays.add(new Delay(200, () -> nextState(firstSampleDepo))));
                    firstTime1 = false;
                } else if (firstTime1 && intakeTimer.milliseconds() > 3500 && !firstTime) {
                    firstTime1 = false;
                    transferPreset(() -> delays.add(new Delay(200, () -> {nextState(secondSampleIntake, 3); intakeSpikeMarkFailure(ITDConstants.HSLIDES_MAX*3/4);})));
                }

                break;
            case 2:
                if (firstTime1) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDES_MAX_AUTO);
                    delays.add(new Delay(100,() -> intakeSpikeMark(ITDConstants.HSLIDES_MAX*3/4)));
                    firstTime1 = false;
                }

                deposit(secondSampleIntake, 2);

                break;
            case 3:
                if (robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && firstTime2) {
                    transferPreset(() -> delays.add(new Delay(200, () -> {nextState(secondSampleDepo); robot.vslides.runToPosition(ITDConstants.VSLIDES_MAX_AUTO);})));
                    firstTime2 = false;
                } else if (firstTime2 && intakeTimer.milliseconds() > 3500 && !firstTime1) {
                    firstTime2 = false;
                    transferPreset(() -> delays.add(new Delay(200, () -> {nextState(thirdSampleIntake, 5); intakeSpikeMarkFailure(ITDConstants.HSLIDES_MAX*3/4);})));
                } else if (follower.atParametricEnd() && follower.getHeadingError() <= FollowerConstants.pathEndHeadingConstraint && firstTime) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    firstTime1 = false;
                    firstTime = false;
                    intakeTimer.reset();
                }

                break;
            case 4:
                if (firstTime1) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDES_MAX_AUTO);
                    delays.add(new Delay(100,() -> intakeSpikeMark(ITDConstants.HSLIDES_MAX*3/4)));
                    firstTime1 = false;
                }

                deposit(thirdSampleIntake, 3);
                break;
            case 5:
                if (robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && firstTime2) {
                    transferPreset(() -> delays.add(new Delay(200, () -> nextState(thirdSampleDepo))));
                    firstTime2 = false;
                } else if (firstTime2 && intakeTimer.milliseconds() > 3500 && !firstTime1) {
                    firstTime2 = false;
                    transferPreset(() -> delays.add(new Delay(200, () -> nextState(park, 7))));
                } else if (follower.atParametricEnd() && follower.getHeadingError() <= FollowerConstants.pathEndHeadingConstraint && firstTime) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    firstTime1 = false;
                    firstTime = false;
                    intakeTimer.reset();
                }

                break;
            case 6:
                deposit(park, 4);

                if (firstTime1) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDES_MAX_AUTO);
                    firstTime1 = false;
                }
                break;
            case 7:
                intakeAtSubmersible();

                break;
            case 8:
                depositCycle(finalpark, 5);

                break;
            case 9:
                intakeAtSubmersible(1000);

                break;
            case 10:
                if (firstTime1) {
                    delays.add(new Delay(500, () -> {basketCycleDepo(); delays.add(new Delay(500, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/3*2, delays)));}));
                    firstTime1 = false;
                }

                depositCycle(victoryLap, 6);

                break;
            case 11:
                if (pathJustComplete()) {
                    robot.vslides.runToPosition(195);
                    delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > 160, () -> {
                        robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.AUTO_RUNG_ARM_FINAL);
                        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.AUTO_RUNG_TILT_FINAL);
                        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
                    }));
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                }

                break;
            case 12: //intakeRetrialFrom7
                intakeAtSubmersibleFailsafe(1000, 8);

                break;
            case 13: //intakeRetrialFrom9
                intakeAtSubmersibleFailsafe(1000, 9);

                break;
        }
    }

    private void intakeAtSubmersible(double millis) {
        if (pathJustComplete() && overallTimer.milliseconds() < 29000) {
            cameraIntake.blindIntake(millis);
        }

        if (firstTime1) {
            ITDColorSensor.DetectionColor color = robot.colorSensor.getColor();
            if (color == robot.allianceColorToDetectionColor() || color == ITDColorSensor.DetectionColor.Yellow || overallTimer.milliseconds() > 29000) {
                firstTime1 = false;
                if (overallTimer.milliseconds() > 29000) {
                    robot.intake.setPower(-0.3f);
                    transfer(() -> {});
                }
                robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
                delays.add(new Delay(400, () -> robot.intake.setPower(-0.6f)));
                transfer(() -> {
                    if (overallTimer.milliseconds() < 29000) {
                        nextState(score);
                    }
                });
            } else if (color != ITDColorSensor.DetectionColor.None) {
                robot.intakeTrapdoor.dropSample(delays, robot.intake);
                intakeTimer.reset();
            } else {
                cameraIntake.update();
            }

            if (cameraIntake.getFlipperRetryCount() >= 3) {
                if (pathState == 7) {
                    transfer(() -> nextState(intakeRetrial, 12));
                } else if (pathState == 9) {
                    transfer(() -> nextState(intakeRetrial, 13));
                }
            }
        }
    }

    private void intakeAtSubmersibleFailsafe(double millis, int nextState) {
        if (pathJustComplete() && overallTimer.milliseconds() < 29000) {
            cameraIntake.blindIntake(millis);
        }

        if (firstTime1) {
            ITDColorSensor.DetectionColor color = robot.colorSensor.getColor();
            if (color == robot.allianceColorToDetectionColor() || color == ITDColorSensor.DetectionColor.Yellow || overallTimer.milliseconds() > 29000) {
                firstTime1 = false;
                if (overallTimer.milliseconds() > 29000) {
                    robot.intake.setPower(-0.3f);
                    transfer(() -> {});
                }
                robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
                delays.add(new Delay(400, () -> robot.intake.setPower(-0.6f)));
                transfer(() -> {
                    if (overallTimer.milliseconds() < 29000) {
                        nextState(score, nextState);
                    }
                });
            } else if (color != ITDColorSensor.DetectionColor.None) {
                robot.intakeTrapdoor.dropSample(delays, robot.intake);
                intakeTimer.reset();
            } else {
                cameraIntake.update();
            }
        }
    }

    private void deposit(PathChain nextPath, int cycle) {
        if (pathJustComplete()) {
            highBasketDeposition(() -> {
                retract();
                robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
                delays.add(new Delay(250, () -> nextState(nextPath)));
            }, cycle);
        }
    }

    private void depositCycle(PathChain nextPath, int cycle) {
        if (pathJustComplete()) {
            depo(cycle, () -> {
                retract();
                robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
                delays.add(new Delay(250, () -> nextState(nextPath)));
                robot.hslides.retract();
            });
        }
    }

    private void intakeAtSubmersible() {
        intakeAtSubmersible(400);
    }

    private void intakeSpikeMark(int pos) {
        robot.hslides.runToPosition(pos, delays);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
    }

    private void intakeSpikeMarkFailure(int pos) {
        robot.hslides.runToPosition(pos, delays);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
    }

    private void transfer(Runnable action) {
        cameraIntake.stop();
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
                robot.depoClaw.close();
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                action.run();
            }));
        })));
    }

    private void transferPreset(Runnable action) {
        robot.depoClaw.open();
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        robot.hslides.retract(() -> {
            delays.add(new Delay(100, () -> robot.intake.setPower(0f)));
            delays.add(new Delay(250, () -> {
                robot.depoClaw.close();
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                action.run();
            }));
            robot.intake.setPower(-0.4f);
        });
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
                    robot.depoClaw.close();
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
            robot.vslides.runToPosition(ITDConstants.VSLIDES_MAX_AUTO);
        }

        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN - 100, () -> {
            robot.depoClaw.close();
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET, ITDConstants.DEPO_TILT_BASKET_AUTO);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.BASKET_DEPO, ITDConstants.VH_MGN_RIGHT_HIGH_BASKET_AUTO);
            delays.add(new Delay(() -> Math.abs(robot.vslides.getAveragedPosition() - 940) < 20, () -> {
                if (cycle == 1) {
                    delays.add(new Delay(475, () -> {
                        robot.depoClaw.open();
                        delays.add(new Delay(250, action));
                    }));
                } else if (cycle == 2) {
                    delays.add(new Delay(500, () -> {
                        robot.depoClaw.open();
                        delays.add(new Delay(100, action));
                    }));
                } else if (cycle == 3) {
                    delays.add(new Delay(400, () -> {
                        robot.depoClaw.open();
                        delays.add(new Delay(100, action));
                    }));
                } else if (cycle == 4) {
                    delays.add(new Delay(550, () -> {
                        robot.depoClaw.open();
                        delays.add(new Delay(100, action));
                    }));
                }
                else if (cycle == 5) {
                    delays.add(new Delay(250, () -> {
                        robot.depoClaw.open();
                        delays.add(new Delay(100, action));
                    }));
                }
            }));
        }));
    }

    private void basketCycleDepo() {
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);

        if (robot.vslides.getTargetPosition() == 0) {
            robot.vslides.runToPosition(ITDConstants.VSLIDES_MAX_AUTO);
        }

        robot.depoClaw.close();
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET, ITDConstants.DEPO_TILT_BASKET_AUTO);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.BASKET_DEPO, ITDConstants.VH_MGN_RIGHT_HIGH_BASKET_AUTO);
    }

    private void depo(int cycle, Runnable action) {
        if (cycle == 5) {
            delays.add(new Delay(250, () -> {
                robot.depoClaw.open();
                delays.add(new Delay(100, action));
            }));
        } else if (cycle == 6) {
            delays.add(new Delay(250, () -> {
                robot.depoClaw.open();
                delays.add(new Delay(100, action));
            }));
        }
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

    private boolean pathJustComplete() {
        boolean result = !follower.isBusy() && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }
}
