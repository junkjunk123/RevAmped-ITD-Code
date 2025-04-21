package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.pedropathing.util.CustomPIDFCoefficients;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDWebcamNew;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideLockServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AutoTeleopCommunication;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.util.Range;

@Config
@Autonomous(name = "BlueFourSampleAuto",group = "Game")
public class BlueFourSampleAuto extends ITDRevAmpedOpMode {
    private RobotRevampedITD robot;
    private DepositionArm depositionArm;
    private IntakeFourbar intakeFourbar;
    private Follower follower;
    private ITDWebcamNew limelight;
    private ElapsedTime overallTimer = new ElapsedTime();
    private int pathState = 0;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = true;
    private boolean depo = true;
    private Pose startPose = new Pose(7.5, 114, 0);
    private Pose firstSampleIntake = new Pose(17.25,127.5, Math.toRadians(-12.5));
    private Pose secondSampleIntake = new Pose(20, 133.5, Math.toRadians(-7));
    private Pose thirdSampleIntake = new Pose(20, 135.5, Math.toRadians(13));
    private Pose firstSubIntake = new Pose(59.7, 94.25, Math.toRadians(270));
    private Pose firstSubDepo = new Pose(19.3, 130.5, Math.toRadians(-26));
    private boolean firstTime3 = true;
    private boolean colorSensorEnabled = true;
    private boolean transferComplete = true;
    private PathChain scorePreload, scoreFirstSample, scoreSecondSample, scoreThirdSample, intakeFromSub1, depoFromSub1, intakeFromSub2, depoFromSub2, intakeFromSub3, depoFromSub3, intakeFromSub4, depoFromSub4, intakeFromSub5, depoFromSub5;
    private boolean stop = false;
    private boolean PIDReset = false;
    private boolean overRideSubIntakeCondition = false;
    private boolean webcam = false;
    private boolean turnOffPedro = false;
    private double translationalPIDFSwitch;
    private Pose limelightDetectionPose = new Pose();
    private CustomPIDFCoefficients largeTranslational;
    private CustomPIDFCoefficients smallTranslational;
    private int intakeState = 0;
    private boolean override = false;
    public static double waitTime = 500;
    private boolean park = false;

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.SAMPLE_AUTO;
    }

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Blue, startPose);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        limelight = new ITDWebcamNew(hardwareMap, "limelight",telemetry);
        depositionArm = new DepositionArm(robot, scheduler.delays, false);
        intakeFourbar = new IntakeFourbar(robot, scheduler.delays);


        AutoTeleopCommunication.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);
        buildPaths();

        robot.vslides.resetPosition();
        robot.hslides.resetPosition();

        follower.setStartingPose(startPose);
        robot.init();

        translationalPIDFSwitch = FollowerConstants.translationalPIDFSwitch;
        largeTranslational = FollowerConstants.translationalPIDFCoefficients;
        smallTranslational = FollowerConstants.secondaryTranslationalPIDFCoefficients;
    }

    @Override
    public void RevAmpedStart() {
        overallTimer.reset();
        robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX, false);
    }

    @Override
    public void RevAmpedLoop() {
        if (!stop && overallTimer.milliseconds() >= 28000) {
            limelight.pause();
            if (pathState >= 4 && pathState % 2 == 0 && park) {
                stop = true;
                scheduler.add(new Delay(200, () -> robot.hslides.retract()));
                intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.MIDDLE);
                robot.vslides.runToPosition(182);
                scheduler.delays.add(new Delay(() -> robot.vslides.getCurrentPosition() > 100, () -> {
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.DOWN_RUNG_ARM_FINAL);
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_FINAL);
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                }));
            }
        }
    }

    @Override
    public void update() {
        telemetry.addData("hasSample",robot.depoClaw.hasSample());
        telemetry.addData("pathCompletion",follower.getCurrentTValue() >= 0.35);
        telemetry.addData("correctPath",follower.getCurrentPath().getLastControlPoint().distanceFrom(new Point(firstSubDepo)) < 4);
        telemetry.update();
        robot.update();
        follower.update();
        autonomousPathUpdate();
    }

    @Override
    public void RevAmpedInitLoop() {
        follower.followPath(scorePreload, true);
    }

    @Override
    public void RevAmpedStop() {
        limelight.pause();
        AutoTeleopCommunication.setStartPose(follower.getPose());
        scheduler.clear();
        robot.close();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                initialPreloadCycle(1, ITDConstants.HSLIDES_MAX, ITDConstants.DEPO_TURRET_AUTO_BASKET_1, scoreFirstSample, true);
                break;
            case 1:
                initialPreloadCycle(2, ITDConstants.HSLIDES_MAX - 25, (ITDConstants.DEPO_TURRET_AUTO_BASKET + ITDConstants.DEPO_TURRET_AUTO_BASKET_2)/2, scoreSecondSample, true);
                break;
            case 2:
                initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_3, () -> nextState(scoreThirdSample), () -> nextState(intakeFromSub1, 4), true);
                break;
            case 3:
                if (firstTime2) {
                    firstTime2 = false;
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    raiseVSlides();
                    depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET, () -> firstTime1 = true);
                    scheduler.delays.add(new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                        dropInBasket();
                        scheduler.add(new Delay(150, () -> {
                            nextState(intakeFromSub1, 14);
                            robot.vslides.retract();
                            depositionArm.resetDepoArmAuto();
                        }));
                    }));
                }

                break;
            case 4:
                //if (firstTime2) {
                //    if (!overRideSubIntakeCondition) {
                //        intakeFromSubWebcam(depoFromSub1);
                //    } else {
                if (firstTime2) {
                    intakeFromSubBlind(depoFromSub1);
                }
                //    }
                //}

                break;
            case 5:
                dropping(intakeFromSub2);

                break;
            case 6:
                //if (firstTime2) {
                //    if (!overRideSubIntakeCondition) {
                //        intakeFromSubWebcam(depoFromSub2);
                //    } else {
                if (firstTime2) {
                    intakeFromSubBlind(depoFromSub2);
                }
                //    }
                //}

                break;
            case 7:
                dropping(intakeFromSub3);

                break;
            case 8:
                //if (firstTime2) {
                //    if (!overRideSubIntakeCondition) {
                //        intakeFromSubWebcam(depoFromSub3);
                //    } else {
                if (firstTime2) {
                    intakeFromSubBlind(depoFromSub3);
                }
                //    }
                //}

                break;
            case 9:
                dropping(intakeFromSub4);

                break;
            case 10:
                //if (firstTime2) {
                //    if (!overRideSubIntakeCondition) {
                //        intakeFromSubWebcam(depoFromSub4);
                //    } else {
                if (firstTime2) {
                    intakeFromSubBlind(depoFromSub4);
                }
                //    }
                //}

                break;
            case 11:
                dropping(intakeFromSub5);

                break;
            case 12:
                //if (firstTime2) {
                //    if (!overRideSubIntakeCondition) {
                //        intakeFromSubWebcam(depoFromSub5);
                //    } else {
                if (firstTime2) {
                    intakeFromSubBlind(depoFromSub5);
                }
                //    }
                //}

                break;
            case 14:
                if (pathJustCompleteSubIntake()) {
                    follower.breakFollowing();
                    park = true;
                }
        }
    }

    public void buildPaths() {
        scorePreload = follower.pathBuilder()
                .addPath(new Path(new BezierLine(startPose, firstSampleIntake)))
                .setLinearHeadingInterpolation(startPose.getHeading(), firstSampleIntake.getHeading(), 0.6)
                .setPathEndTimeoutConstraint(100)
                .build();
        scoreFirstSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(firstSampleIntake, secondSampleIntake)))
                .setLinearHeadingInterpolation(firstSampleIntake.getHeading(), secondSampleIntake.getHeading(), 0.6)
                .setPathEndTimeoutConstraint(100)
                .build();
        scoreSecondSample = follower.pathBuilder()
                .addPath(new BezierPoint(thirdSampleIntake))
                .setConstantHeadingInterpolation(thirdSampleIntake.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        scoreThirdSample = follower.pathBuilder()
                .addPath(new BezierPoint(thirdSampleIntake))
                .setConstantHeadingInterpolation(Math.toRadians(-4))
                .setPathEndTimeoutConstraint(0)
                .build();
        intakeFromSub1 = follower.pathBuilder()
                .addPath(new BezierCurve(thirdSampleIntake, new Pose(59.7, 113.3, firstSubIntake.getHeading()), new Pose(firstSubIntake.getX(), firstSubIntake.getY())))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(100)
                .addPath(new BezierPoint(firstSubIntake))
                .setPathEndTranslationalConstraint(200)
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        depoFromSub1 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, new Pose(60.3, 107.3, firstSubDepo.getHeading()), new Pose(firstSubDepo.getX() - 1, firstSubDepo.getY() + 1, firstSubDepo.getHeading())))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration(0.2)
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        intakeFromSub2 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, new Pose(60.9, 109.6, firstSubIntake.getHeading()), new Pose(firstSubIntake.getX() + 3, firstSubIntake.getY())))
                .setTangentHeadingInterpolation()
                .setPathEndTranslationalConstraint(100)
                .addPath(new BezierPoint(new Pose(firstSubIntake.getX() + 3, firstSubIntake.getY())))
                .setPathEndTranslationalConstraint(200)
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        depoFromSub2 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, new Pose(60.7, 109.8, firstSubDepo.getHeading()), firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration(0.2)
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        intakeFromSub3 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, new Pose(57.8, 112.9, firstSubIntake.getHeading()), new Pose(firstSubIntake.getX() + 6, firstSubIntake.getY())))
                .setTangentHeadingInterpolation()
                .setPathEndTranslationalConstraint(100)
                .addPath(new BezierPoint(new Pose(firstSubIntake.getX() + 6, firstSubIntake.getY())))
                .setPathEndTranslationalConstraint(200)
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        depoFromSub3 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, new Pose(57.8, 112.7, firstSubDepo.getHeading()), firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration(0.2)
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        intakeFromSub4 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, new Pose(60.3, 107.3, firstSubIntake.getHeading()), new Pose(firstSubIntake.getX(), firstSubIntake.getY())))
                .setTangentHeadingInterpolation()
                .setPathEndTranslationalConstraint(100)
                .addPath(new BezierPoint(new Pose(firstSubIntake.getX(), firstSubIntake.getY())))
                .setPathEndTranslationalConstraint(200)
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        depoFromSub4 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, new Pose(60.3, 107.3, firstSubDepo.getHeading()), firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration(0.2)
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        intakeFromSub5 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, new Pose(60.9, 109.6, firstSubIntake.getHeading()), new Pose(firstSubIntake.getX() + 3, firstSubIntake.getY())))
                .setTangentHeadingInterpolation()
                .setGlobalDeceleration()
                .setPathEndTranslationalConstraint(100)
                .addPath(new BezierPoint(new Pose(firstSubIntake.getX() + 3, firstSubIntake.getY())))
                .setPathEndTranslationalConstraint(200)
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        depoFromSub5 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, new Pose(60.7, 109.8, firstSubDepo.getHeading()), firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration(0.2)
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
    }

    public void intakeFromSub(PathChain nextChain) {
        if (pathJustCompleteSubIntake() || (overRideSubIntakeCondition && firstTime)) {
            int temp = pathState;
            webcam = false;
            colorSensorEnabled = true;
            robot.depoClaw.open();
            robot.intakeTrapdoor.close();
            firstTime = false;
            robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);

            scheduler.add(new Delay(200, () -> {
                intakeFourbar.intakeSubAuto();
                robot.hslides.setMult(0.45f);
                robot.intake.setPower(1f);
                robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);

                scheduler.add(new Delay(() -> robot.hslides.getCurrentPosition() > ITDConstants.HSLIDES_MAX - 5, () -> {
                    intakeFourbar.middlePosition();
                    scheduler.add(new Delay(250, () -> {
                        intakeFourbar.intakeSubAuto();
                        robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX/2, false);
                    }).setCancelation(() -> !firstTime2 || pathState != temp));
                }).setCancelation(() -> intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE || pathState != temp || !firstTime2));
            }));
        }

        telemetry.addData("state0","reached");

        if (firstTime2 && !firstTime && colorSensorEnabled) {
            telemetry.addData("state1","searching");
            DetectionColor color = robot.colorSensor.getColor();
            if (robot.correctColor(color)) {
                firstTime2 = false;
                transferSub(nextChain);
            } else {
                if (color != DetectionColor.None) {
                    colorSensorEnabled = false;
                    float hslideMult = robot.hslides.getMult();
                    robot.hslides.setMult(0);
                    robot.intakeTrapdoor.dropSample(robot.colorSensor, robot.intake, () -> {colorSensorEnabled = true; robot.hslides.setMult(hslideMult);});
                }
            }
        }
    }

    public void intakeFromSubBlind(PathChain nextChain) {
        if (pathJustCompleteSubIntake()) {
            int temp = pathState;
            webcam = false;
            colorSensorEnabled = true;
            robot.depoClaw.open();
            robot.intakeTrapdoor.close();
            firstTime = false;
            robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
            intakeFourbar.edgeSampleClearing();
            robot.intake.setPower(-0.8f);
            robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX / 8);

            scheduler.add(new Delay(500, () -> {
                intakeFourbar.intake();
                robot.hslides.setMult(1f);
                robot.intake.setPower(1f);

                scheduler.add(new Delay(200, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX)));

                scheduler.add(new Delay(() -> robot.hslides.getCurrentPosition() > ITDConstants.HSLIDES_MAX - 5, () -> firstTime3 = false).setCancelation(() -> !firstTime3));

                if (!override) {
                    scheduler.add(new Delay(1000, () -> firstTime3 = false).setCancelation(() -> !firstTime3));
                }

                scheduler.add(new Delay(() -> !firstTime3, () -> scheduler.add(new Delay(600, () -> {
                    scheduler.add(new Delay(() -> colorSensorEnabled, () -> {
                        intakeFourbar.transfer();
                        robot.hslides.retract(false);
                        Pose currentPos = follower.getPose();
                        Path advance;
                        if (pathState < 8) {
                            if (currentPos.getX() < 67) {
                                advance = new Path(new BezierPoint(new Point(Range.clip(currentPos.getX() + 3, 0, 69), currentPos.getY())));
                            } else {
                                advance = new Path(new BezierPoint(new Point(Range.clip(currentPos.getX() - 3, 0, 69), currentPos.getY())));
                            }
                        } else {
                            if (currentPos.getX() < 60) {
                                advance = new Path(new BezierPoint(new Point(Range.clip(currentPos.getX() + 3, 0, 69), currentPos.getY())));
                            } else {
                                advance = new Path(new BezierPoint(new Point(Range.clip(currentPos.getX() - 3, 0, 69), currentPos.getY())));
                            }
                        }
                        advance.setConstantHeadingInterpolation(Math.toRadians(270));
                        follower.followPath(advance, true);
                        scheduler.add(new Delay(robot.hslides::isDeadzoned, () -> {
                            resetState();
                            override = true;
                        }).setCancelation(() -> pathState != temp || !firstTime2));
                    }));
                }))).setCancelation(() -> intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE || pathState != temp || !firstTime2));
            }));
        }

        telemetry.addData("state0","reached");

        if (firstTime2 && !firstTime && colorSensorEnabled) {
            telemetry.addData("state1","searching");
            DetectionColor color = robot.colorSensor.getColor();

            if (robot.correctColor(color)) {
                firstTime2 = false;
                scheduler.clear();
                transferSub(nextChain);
            } else {
                if (color != DetectionColor.None) {
                    colorSensorEnabled = false;
                    float hslideMult = robot.hslides.getMult();
                    robot.hslides.setMult(0);
                    robot.intakeTrapdoor.spitSample(robot.colorSensor, robot.intake, () -> {colorSensorEnabled = true; intakeFourbar.intakeAuto(); scheduler.add(new Delay(200, () -> robot.hslides.setMult(hslideMult)));}, true);
                }
            }
        }
    }

    public void intakeFromSubWebcam(PathChain nextChain) {
        telemetry.addData("firstTime",firstTime);

        if (pathJustCompleteSubIntake() || !firstTime3) {
            robot.intakeTrapdoor.close();
            robot.depoClaw.open();
            limelight.start(ITDWebcamNew.DetectionTarget.BlueAndYellow);
            int temp = pathState;
            webcam = true;
            scheduler.add(new Delay(1000, () -> {limelight.pause(); overRideSubIntakeCondition = true; firstTime = true; firstTime1 = true; firstTime2 = true;})
                    .setCancelation(() -> !firstTime1 || pathState != temp || overRideSubIntakeCondition || !firstTime2)
            );

            telemetry.addData("foundSample",limelight.getTargetSample() != null);
        }

        if (!firstTime && firstTime1) {
            limelight.update();
            limelight.updateTargetSample(limelightDetectionPose.getX());
            telemetry.addData("foundSample",limelight.getTargetSample() != null);

            if (limelight.getTargetSample() != null) {
                int temp = pathState;
                robot.hslides.setMult(1f);
                firstTime1 = false;
                Point targetSample = limelight.getTargetSample();
                limelight.pause();
                double targetMovement = 6 - targetSample.getX();
                double extension = targetSample.getY() - 8.5;
                boolean drive;

                if (Math.abs(targetMovement) > 0.5) {
                    drive = true;
                    Path goToSample = new Path(new BezierPoint(new Point(targetMovement + follower.getPose().getX(), firstSubIntake.getY())));
                    goToSample.setConstantHeadingInterpolation(Math.toRadians(270));
                    follower.followPath(goToSample);
                    follower.setTranslationalSwitch(15);
                    follower.setTranslationalPIDF(new CustomPIDFCoefficients(0.51, 0, 0.042, 0));
                    follower.setSecondaryTranslationalPIDF(new CustomPIDFCoefficients(0.51, 0, 0.042, 0));
                    PIDReset = true;
                } else {
                    drive = false;
                }

                if (extension * ITDConstants.TICKS_PER_INCH >= 20) {
                    robot.hslides.runToPosition((int) (extension * ITDConstants.TICKS_PER_INCH));
                    scheduler.add(new Delay(() -> robot.hslides.isDeadzoned() && (!drive || follower.getTranslationalError().getMagnitude() < 0.5), () -> {
                        scheduler.add(new Delay(200, () -> robot.intake.setPower(1f)));
                        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES, ITDConstants.INTAKE_ARM_SNIPE);
                        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES, ITDConstants.INTAKE_TILT_SNIPE);
                        scheduler.add(new Delay(1000, () -> {
                            robot.intake.stop();
                            robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
                            robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER, ITDConstants.INTAKE_TILT_SNIPE);
                            scheduler.add(new Delay(500, () -> {
                                robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES);
                                robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES);
                                robot.intake.setPower(1f);
                                Pose currentPose = follower.getPose();
                                Path targetPoint = new Path(new BezierPoint(new Point(currentPose.getX() - 1, currentPose.getY())));
                                targetPoint.setConstantHeadingInterpolation(Math.toRadians(270));
                                follower.followPath(targetPoint);
                                scheduler.add(new Delay(2000, () -> {
                                    robot.hslides.retract(() -> {
                                        firstTime = false;
                                        firstTime1 = true;
                                        firstTime2 = true;
                                        firstTime3 = false;
                                    });
                                    robot.intake.stop();
                                    intakeFourbar.limelightDetection();
                                }).setCancelation(() -> !firstTime2 || pathState != temp || overRideSubIntakeCondition));
                            }).setCancelation(() -> !firstTime2 || pathState != temp || overRideSubIntakeCondition));
                        }).setCancelation(() -> !firstTime2 || pathState != temp || overRideSubIntakeCondition));
                    }).setMaxTimeToRun(1000));
                } else {
                    robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES);
                    robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES);
                    robot.intake.setPower(1f);
                    scheduler.add(new Delay(1000, () -> {
                        robot.intake.stop();
                        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
                        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER, ITDConstants.INTAKE_TILT_SNIPE);
                        scheduler.add(new Delay(500, () -> {
                            robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES);
                            robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES);
                            robot.intake.setPower(1f);
                            Pose currentPose = follower.getPose();
                            Path targetPoint = new Path(new BezierPoint(new Point(currentPose.getX() - 1, currentPose.getY())));
                            targetPoint.setConstantHeadingInterpolation(Math.toRadians(270));
                            follower.followPath(targetPoint);
                            scheduler.add(new Delay(2000, () -> {
                                firstTime = false;
                                firstTime1 = true;
                                firstTime2 = true;
                                firstTime3 = false;
                                intakeFourbar.limelightDetection();
                                robot.intake.stop();
                            }).setCancelation(() -> !firstTime2 || pathState != temp || overRideSubIntakeCondition));
                        }).setCancelation(() -> !firstTime2 || pathState != temp || overRideSubIntakeCondition));
                    }).setCancelation(() -> !firstTime2 || pathState != temp || overRideSubIntakeCondition));
                }
            }
        }

        if (!firstTime1 && !firstTime && firstTime2) {
            DetectionColor color = robot.colorSensor.getColor();

            if (robot.correctColor(color)) {
                firstTime2 = false;
                transferSub(nextChain);
            } else if (color != DetectionColor.None) {
                firstTime2 = false;
                intakeFourbar.middlePosition();
                scheduler.add(new Delay(200, () -> robot.intakeTrapdoor.spitSample(robot.intake, () -> {
                    robot.hslides.retract(() -> {
                        firstTime = false;
                        firstTime1 = true;
                        firstTime2 = true;
                        firstTime3 = false;
                    });
                    intakeFourbar.limelightDetection();
                })));
            }
        }
    }

    public void dropping(PathChain next) {
        if (follower.getCurrentTValue() >= 0.92 && follower.getCurrentPath().getLastControlPoint().distanceFrom(new Point(firstSubDepo)) < 4 && firstTime) {
            firstTime = false;
            robot.depoClaw.open();
            scheduler.add(new Delay(100, () -> {
                nextState(next);
                scheduler.add(new Delay(() -> robot.depoClaw.reached(DepoClawServo.ClawVoltageState.OPENED), () -> {
                    scheduler.add(new Delay(100, () -> {
                        robot.vslides.retractNoSquID();
                        depositionArm.resetDepoArmAuto();
                    }));
                }));
            }));
        }
    }

    public Pose pose(double x, double y, double heading) {
        Pose temp = new Pose(x, y, heading);
        return MathFunctions.subtractPoses(temp, startPose);
    }

    public Pose convertBack(Pose pose) {
        return MathFunctions.addPoses(pose, startPose);
    }

    public void initialPreloadCycle(int cycle, int hslidePos, float turretPos, PathChain nextMovement, boolean intake) {
        if (firstTime2) {
            scheduler.add(new Delay(() -> transferComplete, () -> {
                scheduler.delays.add(new Delay(450, () -> {
                    if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
                        robot.hslides.runToPositionAuto(hslidePos / 2, false);
                    }

                    intakeFourbar.middlePosition();
                }));

                if (depo) {
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    if (pathState != 0) {
                        raiseVSlides();
                    }
                    depositionArm.autoBasketDepo(turretPos, () -> firstTime1 = true);
                }
            }));
            firstTime2 = false;
        }

        if (pathJustComplete()) {
            if (depo && pathState == 0) {
                raiseVSlides();
            }

            scheduler.delays.addOptionalDelay(!depo, new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                if (depo) {
                    scheduler.addOptionalDelay(pathState != 0, new Delay(waitTime, () -> {
                        dropInBasket();

                        scheduler.add(new Delay(450, () -> {
                            scheduler.add(new Delay(robot.depoArm::belowMGNS, () -> {robot.depoClaw.open(); robot.vslides.startTransfer();}).setCancelation(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> {
                                scheduler.add(new Delay(500, () -> {robot.depoClaw.open(); robot.vslides.startTransfer();}));
                            }));
                            depositionArm.resetDepoArmAuto();
                        }));
                    }));
                } else {
                    scheduler.add(new Delay(robot.depoArm::belowMGNS, () -> robot.depoClaw.open()).setCancelation(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> {
                        scheduler.add(new Delay(500, () -> robot.depoClaw.open()));
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(200, () -> scheduler.delays.addOptionalDelay(cycle != 1, new Delay(200, () -> {
                        intake(hslidePos);
                        Delay colorSensorDelay = new Delay(0, () -> {
                            transferNew(() -> transferComplete = true, false); nextState(nextMovement);
                        });
                        colorSensorDelay.setCancelation(2000, () -> transferNew(() -> nextState(nextMovement, false), false));
                        scheduler.add(new Delay(() -> robot.depoClaw.isOpen() && robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> scheduler.add(colorSensorDelay)));
                        scheduler.add(new Delay(() -> robot.colorSensor.getColor() == DetectionColor.Yellow, robot.intake::stop));
                    }))));
                }
            }));
        }
    }

    public void initialPreloadCycle(float turretPos, Runnable action, Runnable failureAction, boolean intake) {
        if (firstTime2) {
            scheduler.add(new Delay(() -> transferComplete, () -> {
                scheduler.add(new Delay(200, () -> {
                    if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
                        robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX / 2, false);
                    }

                    intakeFourbar.intakePreloadAuto();
                }));

                if (depo) {
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    raiseVSlides();
                    depositionArm.autoBasketDepo(turretPos, () -> firstTime1 = true);
                }
            }));

            firstTime2 = false;
        }

        if (firstTime) {
            firstTime = false;
            scheduler.delays.addOptionalDelay(!depo, new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                if (depo) {
                    dropInBasket();
                    scheduler.add(new Delay(450, () -> {
                        scheduler.add(new Delay(robot.depoArm::belowMGNS, () -> {robot.depoClaw.open(); robot.vslides.startTransfer();}).setCancelation(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> {
                            scheduler.add(new Delay(500, () -> {robot.depoClaw.open(); robot.vslides.startTransfer();}));
                        }));
                        depositionArm.resetDepoArmAuto();
                    }));
                } else {
                    scheduler.add(new Delay(robot.depoArm::belowMGNS, () -> robot.depoClaw.open()).setCancelation(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> {
                        scheduler.add(new Delay(500, () -> robot.depoClaw.open()));
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(300, () -> {
                        intake(ITDConstants.HSLIDES_MAX);
                        Delay colorSensorDelay = new Delay(0, () -> transferNew(action, false, true));
                        colorSensorDelay.setCancelation(2000, () -> transferNew(failureAction, false, true));
                        scheduler.add(new Delay(() -> robot.depoClaw.isOpen() && robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> scheduler.add(colorSensorDelay)));
                        scheduler.add(new Delay(() -> robot.colorSensor.getColor() == DetectionColor.Yellow, robot.intake::stop));
                    }));
                }
            }));
        }
    }

    public void intake() {
        intakeFourbar.intakePreloadAuto();
        robot.intake.setPower(1f);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
    }

    public void intake(int pos) {
        intakeFourbar.intakePreloadAuto();
        robot.hslides.runToPositionAuto(pos, false);
        robot.intake.setPower(1f);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
    }

    public void transfer() {
        transfer(() -> {});
    }

    public void transfer(Runnable action) {
        transfer(action, true);
    }

    public void transfer(Runnable action, boolean useClawSwitch) {
        robot.intake.setPower(1f);
        robot.intakeTrapdoor.close();
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.vslides.startTransfer();
        intakeFourbar.transfer();
        depositionArm.transfer(false);
        scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, robot.depoClaw::open));
        robot.hslides.retract(() -> {scheduler.add(new Delay(150, () -> {
            if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.OPEN) {
                scheduler.add(new Delay(() -> robot.depoClaw.reached(DepoClawServo.ClawVoltageState.OPENED), () -> {
                    scheduler.add(new Delay(200, () -> {
                        robot.intakeTrapdoor.open();
                        robot.depoClaw.looseClose();
                        if (useClawSwitch) {
                            Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                                scheduler.delays.add(new Delay(150, action));
                                robot.intake.stop();
                            });
                            clawDelay.setCancelation(400, () -> {intakeFourbar.intake(); robot.depoClaw.open(); scheduler.add(new Delay(150, () -> {action.run(); robot.intakeTrapdoor.spitSample(robot.intake);}));});
                            scheduler.add(clawDelay);
                        } else {
                            scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
                        }
                    }));
                }));
            } else {
                robot.intakeTrapdoor.open();
                robot.depoClaw.looseClose();
                if (useClawSwitch) {
                    Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                        robot.intake.stop();
                        scheduler.delays.add(new Delay(150, action));
                    });
                    clawDelay.setCancelation(400, () -> {
                        intakeFourbar.intake();
                        robot.depoClaw.open();
                        scheduler.add(new Delay(150, () -> {
                            action.run();
                            robot.intakeTrapdoor.spitSample(robot.intake);
                        }));
                    });
                    scheduler.add(clawDelay);
                } else {
                    scheduler.add(new Delay(250, () -> {
                        robot.intake.stop();
                        action.run();
                    }));
                }
            }
        })); robot.intake.stop();}, false);
    }

    public void transferNew(Runnable action, boolean useClawSwitch, boolean closeLock) {
        robot.intakeTrapdoor.close();
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.vslides.startTransfer();
        intakeFourbar.transfer();
        robot.hslides.retract(() -> {
            scheduler.add(new Delay(150, () -> {
                robot.intakeTrapdoor.open();
                robot.depoClaw.looseClose();
                if (useClawSwitch) {
                    Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                        robot.intake.stop();
                        scheduler.delays.add(new Delay(150, action));
                    });
                    clawDelay.setMaxTimeToRun(500);
                    scheduler.add(clawDelay);
                } else {
                    scheduler.add(new Delay(250, () -> {
                        robot.intake.stop();
                        action.run();
                    }));
                }
            }));
            robot.intake.stop();
        }, closeLock);
    }

    public void transferNew(Runnable action, boolean useClawSwitch) {
        transferNew(action, useClawSwitch, true);
    }

    public void transfer(Runnable action, boolean useClawSwitch, boolean closeLock) {
        robot.intakeTrapdoor.close();
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.vslides.startTransfer();

        if (robot.depoClaw.getCurrentState() == DepoClawServo.ClawState.OPEN) {
            intakeFourbar.middlePosition();
            scheduler.add(new Delay(() -> robot.depoClaw.getCurrentState() == DepoClawServo.ClawState.OPEN, () -> {
                intakeFourbar.transfer();
            }));
        } else {
            intakeFourbar.transfer();
        }

        depositionArm.transfer(false);
        robot.hslides.retract(() -> {scheduler.add(new Delay(150, () -> {
            if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.OPEN) {
                scheduler.add(new Delay(() -> robot.depoClaw.reached(DepoClawServo.ClawVoltageState.OPENED), () -> {
                    scheduler.add(new Delay(200, () -> {
                        robot.intakeTrapdoor.open();
                        robot.depoClaw.looseClose();
                        if (useClawSwitch) {
                            Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                                scheduler.delays.add(new Delay(150, action));
                                robot.intake.stop();
                            });
                            clawDelay.setCancelation(400, () -> {intakeFourbar.intake(); robot.depoClaw.open(); scheduler.add(new Delay(150, () -> {action.run(); robot.intakeTrapdoor.spitSample(robot.intake);}));});
                            scheduler.add(clawDelay);
                        } else {
                            scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
                        }
                    }));
                }));
            } else {
                robot.intakeTrapdoor.open();
                robot.depoClaw.looseClose();
                if (useClawSwitch) {
                    Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                        robot.intake.stop();
                        scheduler.delays.add(new Delay(150, action));
                    });
                    clawDelay.setMaxTimeToRun(500);
                    scheduler.add(clawDelay);
                } else {
                    scheduler.add(new Delay(250, () -> {
                        robot.intake.stop();
                        action.run();
                    }));
                }
            }
        })); robot.intake.stop();}, closeLock);
    }

    public void transferSub(PathChain nextMovement) {
        if (PIDReset) {
            follower.setTranslationalSwitch(translationalPIDFSwitch);
            follower.setTranslationalPIDF(largeTranslational);
            follower.setSecondaryTranslationalPIDF(smallTranslational);
            PIDReset = false;
        }

        limelight.pause();

        robot.vslides.startTransfer();
        robot.depoClaw.open();
        robot.intakeTrapdoor.close();
        depositionArm.transfer();
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);

        if (webcam) {
            if (robot.hslideLock.getCurrentState() == hSlideLockServo.LockState.DOWN) {
                nextState(nextMovement);
                intakeFourbar.transfer();
                scheduler.add(new Delay(200, robot.intake::stop));
                scheduler.add(new Delay(() -> robot.intakeArm.reached(IntakeFourbarArmServo.IntakeVoltageState.TRANSFER), () -> scheduler.add(new Delay(100, this::completeTransfer))));
            } else {
                scheduler.add(new Delay(150, () -> robot.intake.setPower(-1f)));
                robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
                nextState(nextMovement);
                scheduler.add(new Delay(() -> robot.intakeArm.reached(IntakeFourbarArmServo.IntakeVoltageState.PAST_MIDDLE_UP), () -> {
                    robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
                    robot.hslides.retract(() -> scheduler.add(new Delay(() -> robot.intakeArm.reached(IntakeFourbarArmServo.IntakeVoltageState.TRANSFER), () -> {
                        robot.intake.stop();
                        completeTransfer();
                    })));
                }));
            }
        } else {
            robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
            scheduler.add(new Delay(() -> robot.intakeArm.reached(IntakeFourbarArmServo.IntakeVoltageState.PAST_MIDDLE_UP), () -> {
                scheduler.add(new Delay(150, () -> robot.intake.setPower(-1f)));
                nextState(nextMovement);
                robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);

                int delay;
                if (robot.hslides.getCurrentPosition() > ITDConstants.HSLIDES_MAX/2) {
                    delay = 200;
                } else {
                    delay = 300;
                }

                robot.hslides.retract(() -> scheduler.add(new Delay(() -> follower.getCurrentTValue() >= 0.25, () -> {
                    scheduler.add(new Delay(delay, () -> {
                        robot.intake.stop();
                        completeTransfer();
                    }));
                })));
            }));
        }
    }

    private void dropInBasket() {
        scheduler.addOptionalDelay(pathState == 0, new Delay(50, robot.depoClaw::open));
        robot.depoTilt.sampleDepoAutoDownFinal();
    }

    private void completeTransfer() {
        robot.depoClaw.looseClose();
        scheduler.add(new Delay(robot.depoClaw::hasSample, () -> {
            robot.intake.stop();
            scheduler.add(new Delay(() -> follower.getCurrentTValue() >= 0.35 && follower.getCurrentPath().getLastControlPoint().distanceFrom(new Point(firstSubDepo)) < 4, () -> {
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                raiseVSlides();
                depositionArm.autoBasketDepoSub(ITDConstants.DEPO_TURRET_AUTO_BASKET, () -> firstTime1 = false);
            }));
        }));

        scheduler.add(new Delay(75, robot.intakeTrapdoor::open));
    }

    private void nextState(PathChain pathChain) {
        nextState(pathChain, true);
    }

    private void nextState() {
        colorSensorEnabled = true;
        firstTime1 = true;
        pathState++;
        firstTime = true;
        firstTime2 = true;
        depo = true;
        transferComplete = false;
        overRideSubIntakeCondition = false;
    }

    private void nextState(PathChain pathChain, boolean depo) {
        colorSensorEnabled = true;
        firstTime1 = true;
        follower.followPath(pathChain, false);
        pathState++;
        firstTime = true;
        firstTime2 = true;
        firstTime3 = true;
        transferComplete = false;
        this.depo = depo;
        overRideSubIntakeCondition = false;
    }


    private void nextState(PathChain pathChain, int state) {
        colorSensorEnabled = true;
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState = state;
        firstTime = true;
        firstTime2 = true;
        firstTime3 = true;
        depo = true;
        transferComplete = false;
        overRideSubIntakeCondition = false;
    }

    private boolean pathJustComplete() {
        boolean result = !follower.isBusy() && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }

    public void resetState() {
        firstTime1 = true;
        colorSensorEnabled = true;
        firstTime = true;
        firstTime2 = true;
        firstTime3 = true;
        depo = true;
        transferComplete = false;
        overRideSubIntakeCondition = false;
    }

    public boolean turnComplete(double target) {
        return Math.abs(follower.getPose().getHeading() - target) < 0.007;
    }

    public void raiseVSlides() {
        robot.intake.setPower(1f);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO + 15);
        scheduler.delays.add(new Delay(() -> robot.vslides.getCurrentPosition() > ITDConstants.VSLIDE_MIN, () -> scheduler.add(new Delay(200, robot.intake::stop))));
    }

    private boolean pathJustCompleteSubIntake() {
        boolean result = (override || (follower.getHeadingError() < FollowerConstants.pathEndHeadingConstraint && follower.atParametricEnd() || (follower.getPose().getY() <= firstSubIntake.getY() && follower.getPose().getX() >= firstSubIntake.getX())) || (MathFunctions.distance(follower.getPose(), follower.getCurrentPath().getLastControlPoint()) < 4 && follower.getVelocity().getMagnitude() < FollowerConstants.pathEndVelocityConstraint)) && firstTime;

        if (result) {
            firstTime = false;
            override = false;
        }

        return result;
    }

    private void failSafeSubIntake(float prevArmPos, float prevTiltPos, PathChain nextChain) {
        int temp = pathState;
        scheduler.add(new Delay(800, () -> {
            robot.intake.stop();
            robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
            robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER, prevTiltPos);
            scheduler.add(new Delay(500, () -> {
                robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.EDGE_SAMPLES, prevArmPos);
                robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES, prevTiltPos);
                robot.intake.setPower(1f);
                Pose current = follower.getPose();
                follower.followPath(new Path(new BezierPoint(new Point(current.getX(), current.getY() + 1))));
                scheduler.add(new Delay(800, () -> {
                    robot.hslides.retract(() -> {
                        intakeFromSub(nextChain);
                        overRideSubIntakeCondition = true;
                        firstTime = true;
                        firstTime1 = true;
                        firstTime2 = true;
                    });
                    intakeFourbar.middlePosition();
                }));
            }).setCancelation(() -> !firstTime1 || pathState != temp));
        }).setCancelation(() -> !firstTime1 || pathState != temp));
    }
}
