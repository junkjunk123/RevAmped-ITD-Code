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
import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.Centerstage.CSTeleOp;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierCurve;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierPoint;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.purepursuit.util.Range;

@Config
@Autonomous(name = "RedSamplePreloadAuto",group = "Game")
public class RedSamplePreloadAuto extends OpMode {
    @Config
    public static class RedSampleAutoCoordinates {
        public static int slidePos = 300;
        public static double startPoseX = 137, startPoseY = 30, startHeading = Math.PI;
        public static double initialSpecimenScoreX = 111, initialSpecimenScoreY = 66, initialSpecimenScoreHeading = Math.PI;
        public static double firstSampleX = 124, firstSampleY = 18, firstSampleHeading = Math.toRadians(163);
        public static double firstSampleDepoX = 131.75, firstSampleDepoY = 17.75, firstSampleDepoHeading = Math.toRadians(138);
        public static double secondSampleDepoHeading = Math.toRadians(138);
        public static double thirdSampleIntakeX = 121, thirdSampleIntakeY = 14, thirdSampleIntakeHeading = Math.toRadians(207);
        public static double secondSampleIntakeHeading = Math.toRadians(178);
    }

    private Follower follower;
    private DelayManager delays;
    private int pathState = 0;
    private PathChain presetScore, firstSampleIntake, firstSampleDepo, secondSampleIntake, secondSampleDepo, thirdSampleIntake, thirdSampleDepo, park, score, finalpark;
    private RobotRevampedITD robot;
    private Pose startPose = new Pose(RedSampleAutoCoordinates.startPoseX, RedSampleAutoCoordinates.startPoseY, RedSampleAutoCoordinates.startHeading);
    private Pose initialSpecimenIntake = new Pose(RedSampleAutoCoordinates.initialSpecimenScoreX, RedSampleAutoCoordinates.initialSpecimenScoreY - 1, RedSampleAutoCoordinates.initialSpecimenScoreHeading);
    private Pose firstSample = new Pose(RedSampleAutoCoordinates.firstSampleX + 2.5, RedSampleAutoCoordinates.firstSampleY - 2.5, RedSampleAutoCoordinates.firstSampleHeading);
    private Pose firstSampleDepoPosition = new Pose(RedSampleAutoCoordinates.firstSampleDepoX + 0.5, RedSampleAutoCoordinates.firstSampleDepoY - 1.25, RedSampleAutoCoordinates.firstSampleDepoHeading);
    private Pose secondSampleIntakePosition = new Pose(RedSampleAutoCoordinates.firstSampleDepoX - 4, RedSampleAutoCoordinates.firstSampleDepoY - 4.75, RedSampleAutoCoordinates.secondSampleIntakeHeading);
    private Pose thirdSampleIntakePosition = new Pose(RedSampleAutoCoordinates.thirdSampleIntakeX, RedSampleAutoCoordinates.thirdSampleIntakeY, RedSampleAutoCoordinates.thirdSampleIntakeHeading);
    private Pose secondSampleDepoPosition = new Pose(RedSampleAutoCoordinates.firstSampleDepoX, RedSampleAutoCoordinates.firstSampleDepoY - 2, RedSampleAutoCoordinates.firstSampleDepoHeading);
    private Pose parkPose = new Pose(86, 39, Math.toRadians(90));
    private Pose thirdSampleDepoPose = new Pose(firstSampleDepoPosition.getX(), firstSampleDepoPosition.getY() - 1, firstSampleDepoPosition.getHeading());
    private Pose scorePos = new Pose(thirdSampleDepoPose.getX() + 0.25, thirdSampleDepoPose.getY() - 1.25, thirdSampleDepoPose.getHeading());
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean extendHslide = false;
    private boolean firstTime2 = true;
    private boolean intake = false;
    public ElapsedTime overallTimer = new ElapsedTime();
    public ElapsedTime intakeTimer = new ElapsedTime();

    @Override
    public void init() {
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red, follower);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);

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
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(firstSampleDepoPosition.getX(), firstSampleDepoPosition.getY() - 0.25, Point.CARTESIAN))))
                .setLinearHeadingInterpolation(startPose.getHeading(), firstSampleDepoPosition.getHeading(), 0.8)
                .setPathEndTimeoutConstraint(0)
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSampleDepoPosition.getX() + 2, firstSampleDepoPosition.getY() - 2.25, Point.CARTESIAN), new Point(firstSample))))
                .setConstantHeadingInterpolation(firstSample.getHeading())
                .setPathEndTimeoutConstraint(300)
                .setZeroPowerAccelerationMultiplier(2)
                .build();
        firstSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSample), new Point(firstSampleDepoPosition.getX(), firstSampleDepoPosition.getY(), Point.CARTESIAN))))
                .setConstantHeadingInterpolation(RedSampleAutoCoordinates.firstSampleDepoHeading + Math.toRadians(2))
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
                .addPath(new Path(new BezierLine(new Point(thirdSampleIntakePosition), new Point(thirdSampleDepoPose))))
                .setConstantHeadingInterpolation(firstSampleDepoPosition.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        park = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point(thirdSampleDepoPose), new Point(parkPose.getX(), parkPose.getY() - 5, Point.CARTESIAN), new Point(parkPose))))
                .setConstantHeadingInterpolation(parkPose.getHeading())
                .setZeroPowerAccelerationMultiplier(5)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
        score = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point (parkPose), new Point(parkPose.getX(), parkPose.getY() - 5, Point.CARTESIAN), new Point(scorePos))))
                .setConstantHeadingInterpolation(scorePos.getHeading())
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(1)
                .setPathEndTValueConstraint(0.95)
                .build();
        finalpark = follower.pathBuilder()
                .addPath(new Path(new BezierCurve(new Point(scorePos), new Point(parkPose.getX(), parkPose.getY() - 5, Point.CARTESIAN), new Point(parkPose))))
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
                if (pathJustComplete()) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(100, this::intakeSampleLess));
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
                    robot.hslides.runToPosition(robot.hslides.getTargetPosition() + 100);
                    robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                    intakeTimer.reset();
                }

                if (firstTime1 && (robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None || intakeTimer.milliseconds() > 5000) && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) {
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
                if ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None || intakeTimer.milliseconds() > 5000) && firstTime) {
                    transfer(() -> delays.add(new Delay(200, () -> nextState(secondSampleDepo))));
                    firstTime = false;
                } else if (firstTime1) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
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
                if ((robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None || intakeTimer.milliseconds() > 5000) && firstTime) {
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
                follower.setMaxPower(0.8);
                if (pathJustComplete() && overallTimer.milliseconds() < 28000) {
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX-200, delays);
                    robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                    delays.add(new Delay(650, () -> {
                        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.EDGE_SAMPLES);
                        robot.intake.setPower(1f);
                    }));
                    extendHslide = true;
                    intake = true;
                    firstTime2 = true;
                    intakeTimer.reset();
                    delays.add(new Delay(200, () -> {robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE); intakeTimer.reset();}));
                }

                if (intake) {
                    ITDColorSensor.DetectionColor color = robot.colorSensor.getColor();
                    if (color == ITDColorSensor.DetectionColor.None) {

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
                                robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
                                intakeTimer.reset();
                                firstTime2 = true;
                            }));
                        }
                    } else {
                        if (color == ITDColorSensor.DetectionColor.Red || color == ITDColorSensor.DetectionColor.Yellow) {
                            robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
                            delays.add(new Delay(400, () -> {
                                robot.intake.setPower(-0.5f);
                                transfer(() -> {
                                });

                                if (overallTimer.milliseconds() < 26000) {
                                    nextState(score);
                                }
                            }));

                            extendHslide = false;
                            intake = false;
                        } else {
                            robot.intakeTrapdoor.dropSample(delays, robot.intake);
                            intakeTimer.reset();
                        }
                    }
                }

                if (overallTimer.milliseconds() > 28000) {
                    intake = false;
                    ITDColorSensor.DetectionColor color = robot.colorSensor.getColor();
                    if (!(robot.correctColor(robot.colorSensor.getColor())) && color == ITDColorSensor.DetectionColor.None) {
                        robot.intake.setPower(-0.5f);
                    } else {
                        robot.intake.setPower(0);
                    }
                    robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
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
