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
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierCurve;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.purepursuit.util.Range;

@Config
@Autonomous(name = "BlueSampleAuto",group = "Game")
public class BlueSampleAuto extends OpMode {
    @Config
    public static class BlueSampleAutoCoordinates {
        public static int slidePos = 300;
        public static double startPoseX = 6.45, startPoseY = 78, startHeading = 0;
        public static double initialSpecimenScoreX = 33, initialSpecimenScoreY = 78, initialSpecimenScoreHeading = 0;
        public static double firstSampleX = 20, firstSampleY = 126, firstSampleHeading = Math.toRadians(-17);
        public static double firstSampleDepoX = 12.25, firstSampleDepoY = 126.25, firstSampleDepoHeading = Math.toRadians(-42);
        public static double secondSampleDepoHeading = Math.toRadians(-42);
        public static double thirdSampleIntakeX = 23, thirdSampleIntakeY = 130, thirdSampleIntakeHeading = Math.toRadians(27);
        public static double secondSampleIntakeHeading = Math.toRadians(-2);
    }

    private Follower follower;
    private DelayManager delays;
    private int pathState = 0;
    private PathChain presetScore, firstSampleIntake, firstSampleDepo, secondSampleIntake, secondSampleDepo, thirdSampleIntake, thirdSampleDepo, park, score, finalpark;
    private RobotRevampedITD robot;
    private Pose startPose = new Pose(BlueSampleAutoCoordinates.startPoseX, BlueSampleAutoCoordinates.startPoseY, BlueSampleAutoCoordinates.startHeading);
    private Pose initialSpecimenIntake = new Pose(BlueSampleAutoCoordinates.initialSpecimenScoreX, BlueSampleAutoCoordinates.initialSpecimenScoreY, BlueSampleAutoCoordinates.initialSpecimenScoreHeading);
    private Pose firstSample = new Pose(BlueSampleAutoCoordinates.firstSampleX, BlueSampleAutoCoordinates.firstSampleY, BlueSampleAutoCoordinates.firstSampleHeading);
    private Pose firstSampleDepoPosition = new Pose(BlueSampleAutoCoordinates.firstSampleDepoX, BlueSampleAutoCoordinates.firstSampleDepoY, BlueSampleAutoCoordinates.firstSampleDepoHeading);
    private Pose secondSampleIntakePosition = new Pose(BlueSampleAutoCoordinates.firstSampleDepoX + 3, BlueSampleAutoCoordinates.firstSampleDepoY + 4, BlueSampleAutoCoordinates.secondSampleIntakeHeading);
    private Pose thirdSampleIntakePosition = new Pose(BlueSampleAutoCoordinates.thirdSampleIntakeX, BlueSampleAutoCoordinates.thirdSampleIntakeY, BlueSampleAutoCoordinates.thirdSampleIntakeHeading);
    private Pose secondSampleDepoPosition = new Pose(BlueSampleAutoCoordinates.firstSampleDepoX - 0.5, BlueSampleAutoCoordinates.firstSampleDepoY + 0.5, BlueSampleAutoCoordinates.firstSampleDepoHeading);
    private Pose parkPose = new Pose(58, 105, Math.toRadians(270));
    private Pose scorePos = firstSampleDepoPosition;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean extendHslide = false;
    public ElapsedTime overallTimer = new ElapsedTime();

    @Override
    public void init() {
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Blue, follower);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);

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
        telemetry.update();
    }

    @Override
    public void stop() {
        AllianceColorInstance.setStartPose(follower.getPose());
        delays.clear();
    }

    public void buildPaths() {
        presetScore = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(initialSpecimenIntake))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(initialSpecimenIntake), new Point(firstSample))))
                .setConstantHeadingInterpolation(firstSample.getHeading())
                .setPathEndTimeoutConstraint(300)
                .setZeroPowerAccelerationMultiplier(2)
                .build();
        firstSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSample), new Point(firstSampleDepoPosition))))
                .setConstantHeadingInterpolation(BlueSampleAutoCoordinates.firstSampleDepoHeading)
                .setPathEndTimeoutConstraint(0)
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSampleDepoPosition), new Point(secondSampleIntakePosition))))
                .setConstantHeadingInterpolation(secondSampleIntakePosition.getHeading())
                .build();
        secondSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(secondSampleIntakePosition), new Point(secondSampleDepoPosition))))
                .setConstantHeadingInterpolation(firstSampleDepoPosition.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(secondSampleDepoPosition), new Point(thirdSampleIntakePosition))))
                .setConstantHeadingInterpolation(thirdSampleIntakePosition.getHeading())
                .build();
        thirdSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(thirdSampleIntakePosition), new Point(firstSampleDepoPosition))))
                .setConstantHeadingInterpolation(firstSampleDepoPosition.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        park = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point(firstSampleDepoPosition), new Point(parkPose.getX(), parkPose.getY() + 5, Point.CARTESIAN), new Point(parkPose))))
                .setConstantHeadingInterpolation(parkPose.getHeading())
                .setZeroPowerAccelerationMultiplier(5)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
        score = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point (parkPose), new Point(parkPose.getX(), parkPose.getY() + 5, Point.CARTESIAN), new Point(scorePos))))
                .setConstantHeadingInterpolation(scorePos.getHeading())
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
        finalpark = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point(scorePos), new Point(parkPose.getX(), parkPose.getY() + 5, Point.CARTESIAN), new Point(parkPose))))
                .setConstantHeadingInterpolation(parkPose.getHeading())
                .setZeroPowerAccelerationMultiplier(5)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                if (firstTime) {
                    rungDeposition();
                }

                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, 108/255f);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, 37/255f);
                    robot.vslides.runToPosition(200);
                    delays.add(new Delay(300, () -> {robot.depoClaw.open();}));
                    delays.add(new Delay(300, () -> {
                        nextState(firstSampleIntake);
                        follower.setMaxPower(0.8);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        delays.add(new Delay(200, this::collapseFromRungDeposit));
                    }));
                }

                break;
            case 1:
                if (pathJustComplete() && !(robot.getCycleState() == RobotRevampedITD.CycleState.HIGH_BASKET_DEPO)) {
                    follower.setMaxPower(1);
                    intakeSample();
                    robot.intake.setPower(1f);
                }

                if (firstTime1 && robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) {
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
                        robot.intake.setPower(1f);
                    }, 1);
                }

                break;
            case 3:
                if (robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && firstTime) {
                    transfer(() -> delays.add(new Delay(200, () -> nextState(secondSampleDepo))));
                    firstTime = false;
                } else if (firstTime1) {
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    firstTime1 = false;
                }

                break;
            case 4:
                if (firstTime) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(100, this::intakeSampleLess));
                    delays.add(new Delay(() -> Math.abs(robot.vslides.getTargetPosition() - robot.vslides.getAveragedPosition()) < 20, () -> highBasketDeposition(() -> {
                        retract();
                        nextState(thirdSampleIntake);
                        robot.intake.setPower(1f);
                    }, 2)));
                    firstTime = false;
                }
                break;
            case 5:
                if (robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && firstTime) {
                    transfer(() -> delays.add(new Delay(200, () -> nextState(thirdSampleDepo))));
                    firstTime = false;
                } else if (firstTime1) {
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    firstTime1 = false;
                }

                break;
            case 6:
                if (firstTime) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(() -> Math.abs(robot.vslides.getTargetPosition() - robot.vslides.getAveragedPosition()) < 20, () -> highBasketDeposition(() -> {
                        retract();
                        nextState(park);
                    }, 3)));
                    firstTime = false;
                }
                break;
            case 7:
                follower.setMaxPower(0.8);
                if (pathJustComplete()) {
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX-200, delays, robot.depoClaw);
                    robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                    delays.add(new Delay(500, () -> {
                        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
                        robot.intake.setPower(1f);
                    }));
                    extendHslide = true;
                }

                if (extendHslide) {
                    ITDColorSensor.DetectionColor color = robot.colorSensor.getColor();
                    if (color == ITDColorSensor.DetectionColor.None) {
                        extendFurther();
                        extendHslide = false;
                        delays.add(new Delay(100, () -> extendHslide = true));
                    } else {
                        if (color == ITDColorSensor.DetectionColor.Blue || color == ITDColorSensor.DetectionColor.Yellow) {
                            robot.intake.setPower(-0.5f);
                            transfer(() -> {});

                            if (overallTimer.milliseconds() < 26000) {
                                nextState(score);
                            };

                            extendHslide = false;
                        } else {
                            robot.intakeTrapdoor.dropSample(delays, robot.intake);
                            delays.add(new Delay(500, () -> robot.intake.setPower(1f)));
                        }
                    }
                }

                break;
            case 8:
                if (pathJustComplete()) {
                    highBasketDeposition(() -> {
                        retract();
                        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
                        delays.add(new Delay(500, () -> nextState(finalpark, 7)));
                    }, 4);
                }

                break;
        }
    }

    private void extendFurther() {
        int currentPos = robot.hslides.getCurrentPosition();
        currentPos = Range.clip(currentPos + 50, ITDConstants.HSLIDES_MAX - 200, ITDConstants.HSLIDES_MAX);
        robot.hslides.runToPosition(currentPos);
    }

    private void intakeSample() {
        delays.add(new Delay(100, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX, delays, robot.depoClaw)));
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        //robot.intake.setPower(1f);
    }

    private void intakeSampleLess() {
        delays.add(new Delay(100, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX-100, delays, robot.depoClaw)));
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        //robot.intake.setPower(1f);
    }

    private void rungDeposition() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
        robot.vslides.runToPosition(BlueSampleAutoCoordinates.slidePos);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, 156/255f);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, 145/255f);
    }

    private void collapseFromRungDeposit() {
        robot.vslides.retract();
        robot.depoClaw.close();
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
    }

    /*
    private void transfer(Runnable action) {
        robot.depoClaw.open();
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER, 164/255f);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        delays.add(new Delay(200,() -> robot.hslides.retract(() -> {
            delays.add(new Delay(250, () -> robot.intake.setPower(0f)));
            delays.add(new Delay(500, () -> {
                robot.depoClaw.looseClose();
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                action.run();
            }));
        })));
    }

     */

    private void transfer(Runnable action) {
        robot.depoClaw.open();
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER, 164/255f);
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

    /*
    private void highBasketDeposition(Runnable action) {
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_HIGH_BASKET);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> {
            robot.depoClaw.close();
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.BASKET_DEPO);
            delays.add(new Delay(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_HIGH_BASKET) < 25, () -> {
                delays.add(new Delay(300, () -> {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.BASKET);
                }));
                delays.add(new Delay(750, ()-> {
                    robot.depoClaw.open();
                    delays.add(new Delay(200, action));
                }));
            }));
        }));
    }

     */

    private void highBasketDeposition(Runnable action, int cycle) {
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_HIGH_BASKET);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN - 100, () -> {
            robot.depoClaw.close();
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.BASKET_DEPO);
            delays.add(new Delay(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_HIGH_BASKET) < 25, () -> {
                delays.add(new Delay(100, () -> robot.depoWrist.setCurrentState(DepoWristServo.WristState.BASKET)));
                if (cycle == 1) {
                    delays.add(new Delay(400, () -> {
                        robot.depoClaw.open();
                        delays.add(new Delay(100, action));
                    }));
                } else if (cycle == 2) {
                    delays.add(new Delay(500, () -> {
                        robot.depoClaw.open();
                        delays.add(new Delay(100, action));
                    }));
                } else if (cycle == 3 || cycle == 4) {
                    delays.add(new Delay(400, () -> {
                        robot.depoClaw.open();
                        delays.add(new Delay(100, action));
                    }));
                }
            }));
        }));
    }

    /*
    private void retract() {
        robot.depoClaw.close();
        delays.add(new Delay(200, () -> {
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
            delays.add(new Delay(300, () -> {
                robot.vslides.retract();
            }));
        }));
    }

     */

    private void retract() {
        robot.depoClaw.close();
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
        delays.add(new Delay(200, () -> {
            robot.vslides.retract();
        }));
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
    }

    private void nextState(PathChain pathChain, int state) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState = state;
        firstTime = true;
    }

    private void nextState() {
        firstTime1 = true;
        pathState++;
        firstTime = true;
    }

    private boolean pathJustComplete() {
        boolean result = !follower.isBusy() && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }
}
