package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;

@Autonomous(name = "RedWorldsSampleAuto",group = "Game")
public class RedWorldsSampleAuto extends ITDRevAmpedOpMode {
    private RobotRevampedITD robot;
    private DepositionArm depositionArm;
    private IntakeFourbar intakeFourbar;
    private Follower follower;
    private AutoMethods autoMethods;
    private ElapsedTime overallTimer = new ElapsedTime();
    private int pathState = 0;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = true;
    private Pose startPose = new Pose(7.5, 114, Math.toRadians(0));
    private Pose firstSampleIntake = new Pose(20,123.25, Math.toRadians(-8));
    private Pose secondSampleIntake = new Pose(20, 136.5, Math.toRadians(-7));
    private Pose thirdSampleIntake = new Pose(20, 136.5, Math.toRadians(11));
    private Pose firstSubIntake = new Pose(57, 94, Math.toRadians(270));
    private Pose firstSubIntakeControlPoint = new Pose(56.3, 134.4, Math.toRadians(270));
    private Pose firstSubDepo = new Pose(19, 134.5, Math.toRadians(0));
    private PathChain scorePreload, scoreFirstSample, scoreSecondSample, scoreThirdSample, intakeFromSub1, depoFromSub1, intakeFromSub2, depoFromSub2, intakeFromSub3, depoFromSub3, intakeFromSub4, depoFromSub4, intakeFromSub5, depoFromSub5;

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.SAMPLE_AUTO;
    }

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red, startPose);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        depositionArm = new DepositionArm(robot, scheduler.delays, false);
        intakeFourbar = new IntakeFourbar(robot, scheduler.delays);
        autoMethods = new AutoMethods(robot, scheduler.delays, intakeFourbar, depositionArm);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        buildPaths();

        robot.vslides.resetPosition();
        robot.hslides.resetPosition();

        follower.setStartingPose(startPose);
        robot.init();
        follower.followPath(scorePreload, true);
    }

    @Override
    public void RevAmpedStart() {
        overallTimer.reset();
    }

    private void buildPaths() {
        scorePreload = follower.pathBuilder()
                .addPath(new Path(new BezierLine(startPose, firstSampleIntake)))
                .setConstantHeadingInterpolation(firstSampleIntake.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        scoreFirstSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(firstSampleIntake, secondSampleIntake)))
                .setConstantHeadingInterpolation(secondSampleIntake.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        scoreSecondSample = follower.pathBuilder()
                .addPath(new BezierPoint(secondSampleIntake))
                .setConstantHeadingInterpolation(thirdSampleIntake.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        scoreThirdSample = follower.pathBuilder()
                .addPath(new BezierPoint(secondSampleIntake))
                .setConstantHeadingInterpolation(Math.toRadians(-4))
                .setPathEndTimeoutConstraint(0)
                .build();
        intakeFromSub1 = follower.pathBuilder()
                .addPath(new BezierCurve(secondSampleIntake, firstSubIntakeControlPoint, firstSubIntake))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(0)
                .setZeroPowerAccelerationMultiplier(5)
                .setPathEndTimeoutConstraint(100)
                .build();
        depoFromSub1 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, firstSubIntakeControlPoint, firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .build();
        intakeFromSub2 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, new Pose(firstSubIntake.getX() + 1.75, firstSubIntake.getY(), firstSubIntake.getHeading())))
                .setTangentHeadingInterpolation()
                .setZeroPowerAccelerationMultiplier(5)
                .setPathEndTimeoutConstraint(100)
                .build();
        depoFromSub2 = follower.pathBuilder()
                .addPath(new BezierCurve(new Pose(firstSubIntake.getX() + 1.75, firstSubIntake.getY(), firstSubIntake.getHeading()),
                        new Pose(firstSubIntake.getX() + 3.75, firstSubIntakeControlPoint.getY(), firstSubDepo.getHeading()), firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .build();
        intakeFromSub3 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, new Pose(firstSubIntake.getX() + 3.5, firstSubIntake.getY(), firstSubIntake.getHeading())))
                .setTangentHeadingInterpolation()
                .setZeroPowerAccelerationMultiplier(5)
                .setPathEndTimeoutConstraint(100)
                .build();
        depoFromSub3 = follower.pathBuilder()
                .addPath(new BezierCurve(new Pose(firstSubIntake.getX() + 3.5, firstSubIntake.getY(), firstSubIntake.getHeading()),
                        new Pose(firstSubIntake.getX() + 5.5, firstSubIntakeControlPoint.getY(), firstSubDepo.getHeading()), firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .build();
        intakeFromSub4 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, new Pose(firstSubIntake.getX() + 5.25, firstSubIntake.getY(), firstSubIntake.getHeading())))
                .setTangentHeadingInterpolation()
                .setZeroPowerAccelerationMultiplier(5)
                .setPathEndTimeoutConstraint(100)
                .build();
        depoFromSub4 = follower.pathBuilder()
                .addPath(new BezierCurve(new Pose(firstSubIntake.getX() + 5.25, firstSubIntake.getY(), firstSubIntake.getHeading()),
                        new Pose(firstSubIntake.getX() + 7.25, firstSubIntakeControlPoint.getY(), firstSubDepo.getHeading()), firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .build();
        intakeFromSub5 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, new Pose(firstSubIntake.getX() + 7, firstSubIntake.getY(), firstSubIntake.getHeading())))
                .setTangentHeadingInterpolation()
                .setZeroPowerAccelerationMultiplier(5)
                .setPathEndTimeoutConstraint(100)
                .build();
        depoFromSub5 = follower.pathBuilder()
                .addPath(new BezierCurve(new Pose(firstSubIntake.getX() + 7, firstSubIntake.getY(), firstSubIntake.getHeading()),
                        new Pose(firstSubIntake.getX() + 9, firstSubIntakeControlPoint.getY(), firstSubDepo.getHeading()), firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .build();
    }

    @Override
    public void RevAmpedLoop() {
        autonomousPathUpdate();
    }

    @Override
    public void update() {
        follower.update();
        robot.update();
        telemetry.update();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                //FIRST PRELOAD INTAKE + INITIAL PRELOAD SCORE
                scheduler.run("case0", () -> {
                    robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX / 2, false);
                    intakeFourbar.intakePreloadAuto();
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_1, () -> firstTime1 = false);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                    firstTime2 = false;
                    scheduler.add(new Delay(() -> robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25 && !firstTime1, () -> {
                        scheduler.add(new Delay(50, robot.depoClaw::open));
                        robot.depoTilt.sampleDepoAutoDownFinal();
                        scheduler.add(new Delay(200, () -> {
                            robot.intake.setPower(1f);
                            robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX, false);
                            robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                            /*
                            scheduler.add(new Delay(this::pathJustComplete, () -> scheduler.add(new Delay(() -> robot.colorSensor.getColor() == DetectionColor.Yellow, () -> autoMethods.transferPreload(() -> nextState(scoreFirstSample)))
                                    .setCancelation(2500, () -> {
                                        autoMethods.retractIntakePreload();
                                        scheduler.add(new Delay(400, () -> {
                                            nextState(scoreFirstSample, 2);
                                            scheduler.clear();
                                        }));
                                    }))));
                             */
                            scheduler.add(new Delay(50, () -> {
                                robot.vslides.retract(() -> nextState(scoreFirstSample));
                                depositionArm.resetDepoArm();
                            }));
                        }));
                    }));
                });


                if (pathJustComplete()) {
                    scheduler.add(new Delay(() -> robot.colorSensor.getColor() == DetectionColor.Yellow, () -> autoMethods.transferPreload(() -> nextState(scoreFirstSample)))
                                    .setCancelation(2500, () -> {
                                        autoMethods.retractIntakePreload();
                                        scheduler.add(new Delay(400, () -> {
                                            nextState(scoreFirstSample, 2);
                                            scheduler.clear();
                                        }));
                                    }));
                }

                break;
            case 1:
                //SECOND PRELOAD INTAKE + FIRST PRELOAD SCORE
                scheduler.run("case1",() -> {
                    robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX / 2, false);
                    intakeFourbar.intakePreloadAuto();
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_1, () -> firstTime1 = false);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                });

                if (pathJustComplete()) {
                    scheduler.add(new Delay(() -> robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25 && !firstTime1, () -> {
                        scheduler.add(new Delay(50, robot.depoClaw::open));
                        robot.depoTilt.sampleDepoAutoDownFinal();
                        scheduler.add(new Delay(200, () -> {
                            robot.intake.setPower(1f);
                            robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX, false);
                            robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                            /*
                            scheduler.add(new Delay(() -> robot.colorSensor.getColor() == DetectionColor.Yellow, () -> autoMethods.transferPreload(() -> nextState(scoreSecondSample, 3)))
                                    .setCancelation(2500, () -> {autoMethods.retractIntakePreload(); scheduler.add(new Delay(400, () -> {nextState(scoreSecondSample, 4); scheduler.clear();}));}));
                             */
                            scheduler.add(new Delay(50, () -> {
                                robot.vslides.retract(() -> nextState(scoreSecondSample, 3));
                                depositionArm.resetDepoArm();
                            }));
                        }));
                    }));
                }

                break;
            case 2:
                //FIRST PRELOAD INTAKE FAILURE
                scheduler.run("case2Initial",() -> {
                    robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX / 2, false);
                    intakeFourbar.intakePreloadAuto();
                });

                if (pathJustComplete()) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX, false);
                    robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                    /*
                    scheduler.add(new Delay(() -> robot.colorSensor.getColor() == DetectionColor.Yellow, () -> autoMethods.transferPreload(() -> nextState(scoreSecondSample)))
                            .setCancelation(2500, () -> {autoMethods.retractIntakePreload(); scheduler.add(new Delay(400, () -> {nextState(scoreSecondSample, 4); scheduler.clear();}));}));

                     */
                    scheduler.add(new Delay(50, () -> {
                        robot.vslides.retract(() -> nextState(scoreSecondSample));
                        depositionArm.resetDepoArm();
                    }));
                }

                break;
            case 3:
                //SECOND SAMPLE SCORE + THIRD SAMPLE INTAKE
                scheduler.run("case3Initial",() -> {
                    robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX / 2, false);
                    intakeFourbar.intakePreloadAuto();
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_1, () -> firstTime1 = false);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                    scheduler.add(new Delay(() -> robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25 && !firstTime1, () -> {
                        scheduler.add(new Delay(50, robot.depoClaw::open));
                        robot.depoTilt.sampleDepoAutoDownFinal();
                        scheduler.add(new Delay(200, () -> {
                            robot.intake.setPower(1f);
                            robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX, false);
                            robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                            /*
                            scheduler.add(new Delay(() -> robot.colorSensor.getColor() == DetectionColor.Yellow, () -> autoMethods.transferPreload(() -> nextState(scoreThirdSample, 5)))
                                    .setCancelation(2500, () -> {autoMethods.retractIntakePreload(); scheduler.add(new Delay(400, () -> {nextState(scoreThirdSample); scheduler.clear();}));}));

                             */
                            scheduler.add(new Delay(50, () -> {
                                robot.vslides.retract(() -> nextState(scoreThirdSample, 5));
                                depositionArm.resetDepoArm();
                            }));
                        }));
                    }));
                });

                break;
            case 4:
                //SECOND PRELOAD INTAKE FAILURE
                scheduler.run("case4Initial",() -> {
                    robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX / 2, false);
                    intakeFourbar.intakePreloadAuto();
                });

                if (pathJustComplete()) {
                    robot.intake.setPower(1f);
                    robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX, false);
                    robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                    /*
                    scheduler.add(new Delay(() -> robot.colorSensor.getColor() == DetectionColor.Yellow, () -> autoMethods.transferPreload(() -> nextState(scoreThirdSample)))
                            .setCancelation(2500, () -> {autoMethods.retractIntakePreload(); scheduler.add(new Delay(400, () -> {nextState(intakeFromSub1, 6); scheduler.clear();}));}));

                     */
                    scheduler.add(new Delay(50, () -> {
                        robot.vslides.retract(() -> nextState(scoreThirdSample));
                        depositionArm.resetDepoArm();
                    }));
                }

                break;
            case 5:
                //SCORE THIRD SAMPLE
                scheduler.run("case5Initial",() -> {
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_1, () -> firstTime1 = false);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                    scheduler.add(new Delay(() -> robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25 && !firstTime1, () -> {
                        scheduler.add(new Delay(50, robot.depoClaw::open));
                        robot.depoTilt.sampleDepoAutoDownFinal();
                        scheduler.add(new Delay(200, () -> {
                            depositionArm.resetDepoArm();
                            robot.vslides.retract();
                            nextState(intakeFromSub1);
                        }));
                    }));
                });

                break;
            case 6:
                //SUB INTAKE 1

                break;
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

    private boolean pathJustComplete() {
        boolean result = !follower.isBusy() && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }
}
