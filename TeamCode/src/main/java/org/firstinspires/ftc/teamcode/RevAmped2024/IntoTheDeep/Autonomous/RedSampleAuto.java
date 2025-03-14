package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;

@Autonomous(name = "RedSampleAuto",group = "Game")
public class RedSampleAuto extends OpMode {
    private RobotRevampedITD robot;
    private Scheduler scheduler;
    private DepositionArm depositionArm;
    private IntakeFourbar intakeFourbar;
    private Follower follower;
    private ElapsedTime overallTimer = new ElapsedTime();
    private int pathState = 0;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = true;
    private boolean depo = true;
    private Pose startPose = new Pose(7.5, 114, 0);
    private Pose firstSampleIntake = pose(23,143.25, Math.toRadians(-23.5));
    private Pose secondSampleIntake = pose(20, 136.5, Math.toRadians(-7));
    private Pose thirdSampleIntake = pose(20, 136.5, Math.toRadians(11));
    private Pose firstSubIntake = pose(57, 95, Math.toRadians(270));
    private Pose firstSubIntakeControlPoint = pose(56.3, 134.4, Math.toRadians(270));
    private Pose firstSubDepo = pose(19, 134.5, Math.toRadians(0));
    private AtomicInteger turnDirection = new AtomicInteger(0);
    private AtomicBoolean turnNeeded = new AtomicBoolean(false);
    private AtomicInteger iterations = new AtomicInteger();
    private AtomicBoolean largeTurnLeft = new AtomicBoolean();
    private boolean turnAllowed = false;
    private PathChain scorePreload, scoreFirstSample, scoreSecondSample, scoreThirdSample, intakeFromSub1, depoFromSub1, intakeFromSub2, depoFromSub2, intakeFromSub3, depoFromSub3, intakeFromSub4, depoFromSub4, intakeFromSub5, depoFromSub5;
    private int turnDeg;
    private boolean stop = false;

    @Override
    public void init() {
        scheduler = new Scheduler();
        robot = new RobotRevampedITD(this, RobotRevampedITD.OpModeType.SAMPLE_AUTO, RobotRevampedITD.AllianceColor.Red, startPose, scheduler.delays);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        depositionArm = new DepositionArm(robot, scheduler.delays, false);
        intakeFourbar = new IntakeFourbar(robot, scheduler.delays);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        buildPaths();
        follower.setStartingPose(new Pose());
        //follower.setStartingPose(startPose);
        robot.init();
    }

    @Override
    public void start() {
        overallTimer.reset();
        robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX, false);
    }

    @Override
    public void loop() {
        if (!stop) {
            robot.update();
            follower.update();
            scheduler.update();
            telemetry.update();
            autonomousPathUpdate();
        }

        if (!stop && overallTimer.milliseconds() >= 30000) {
            if (pathState >= 4 && pathState % 2 == 0) {
                scheduler.add(new Delay(200, () -> robot.hslides.retract()));
                intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.MIDDLE);
                robot.vslides.runToPosition(162);
                scheduler.delays.add(new Delay(() -> robot.vslides.getCurrentPosition() > 100, () -> {
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, ITDConstants.DOWN_RUNG_ARM_FINAL);
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, ITDConstants.DOWN_RUNG_TILT_FINAL);
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
                }));
            }
        }

        telemetry.addData("pathstate",pathState);
        telemetry.addData("heading",follower.getPose().getHeading());
        telemetry.addData("color",robot.colorSensor.getColor());
        telemetry.addData("correct",robot.correctColor());
    }

    @Override
    public void init_loop() {
        follower.followPath(scorePreload, true);
        telemetry.update();
    }

    @Override
    public void stop() {
        try {
            AllianceColorInstance.setStartPose(follower.getPose());
            scheduler.clear();
            robot.close();
        } catch (Exception e) {}
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                initialPreloadCycle(1, ITDConstants.HSLIDES_MAX, ITDConstants.DEPO_TURRET_AUTO_BASKET_1, scoreFirstSample, true);
                break;
            case 1:
                initialPreloadCycle(2, ITDConstants.HSLIDES_MAX - 40, ITDConstants.DEPO_TURRET_NEUTRAL, scoreSecondSample, true);
                break;
            case 2:
                initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_3, () -> nextState(scoreThirdSample), () -> nextState(intakeFromSub1, 4), true);
                break;
            case 3:
                if (firstTime2) {
                    firstTime2 = false;
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                    depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_NEUTRAL, () -> firstTime1 = true);
                    scheduler.delays.add(new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                        dropInBasket();
                        scheduler.add(new Delay(150, () -> {
                            nextState(intakeFromSub1);
                            robot.vslides.retract();
                            depositionArm.resetDepoArm();
                        }));
                    }));
                }

                break;
            case 4:
                intakeFromSub(depoFromSub1);

                break;
            case 5:
                dropping(intakeFromSub2);

                break;
            case 6:
                intakeFromSub(depoFromSub2);

                break;
            case 7:
                dropping(intakeFromSub3);

                break;
            case 8:
                intakeFromSub(depoFromSub3);

                break;
            case 9:
                dropping(intakeFromSub4);

                break;
            case 10:
                intakeFromSub(depoFromSub4);

                break;
            case 11:
                dropping(intakeFromSub5);

                break;
            case 12:
                intakeFromSub(depoFromSub5);

                break;
            case 13:
                dropping(intakeFromSub1);

                break;
        }
    }

    public void buildPaths() {
        scorePreload = follower.pathBuilder()
                .addPath(new Path(new BezierLine(startPose, firstSampleIntake)))
                .setConstantHeadingInterpolation(firstSampleIntake.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        scoreFirstSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(firstSampleIntake, secondSampleIntake)))
                .setLinearHeadingInterpolation(firstSampleIntake.getHeading(), secondSampleIntake.getHeading(), 0.6)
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

    public void intakeFromSub(PathChain nextChain) {
        int pathState1 = pathState;
        if ((follower.atParametricEnd() || follower.getPose().getY() <= firstSubIntake.getY()) && firstTime) {
            turnDirection.set(0);
            robot.intakeTrapdoor.close();
            firstTime = false;
            robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);

            intakeFourbar.edgeSampleClearing();
            robot.intake.setPower(-0.7f);

            double delay = 400;

            if (pathState == 4) {
                delay = 600;
            }

            scheduler.delays.add(new Delay(delay, () -> {
                robot.hslides.setMult(1f);
                robot.intake.stop();
                robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/8);
                scheduler.add(new Delay(200, () -> {
                    intakeFourbar.intakeAuto();
                    scheduler.add(new Delay(200, () -> {
                        robot.hslides.setMult(0.45f);
                        robot.intake.setPower(1f);
                        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                        scheduler.add(new Delay(() -> robot.hslides.getCurrentPosition() > ITDConstants.HSLIDES_MAX - 5, () -> {
                            intakeFourbar.middlePosition();
                            scheduler.add(new Delay(250, () -> {
                                intakeFourbar.intake();
                                robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX/2, false);
                                scheduler.add(new Delay(() -> robot.hslides.getCurrentPosition() > ITDConstants.HSLIDES_MAX - 5, () -> {
                                    turnDeg = 5;
                                    turnDirection.set(1);
                                    turnNeeded.set(true);
                                }).setCancelation(() -> pathState != pathState1));
                            }));
                        }).setCancelation(() -> intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE));
                    }));
                }));
            }));
        }

        if (firstTime2 && !firstTime) {
            ITDColorSensor.DetectionColor color = robot.colorSensor.getColor();
            if (robot.correctColor(color)) {
                turnNeeded.set(false);
                firstTime2 = false;
                scheduler.delays.addOptionalDelay(turnDeg == 0, new Delay(turnDeg*100, () -> scheduler.add(new Delay(300, () -> {
                    transferSub(nextChain);
                    scheduler.add(new Delay(200, () -> robot.intake.setPower(-0.5f)));
                }))));

                if (turnDeg != 0) {
                    turnDeg = 0;
                    follower.turnTo(Math.toRadians(270));
                }
            } else {
                if (color != ITDColorSensor.DetectionColor.None) {
                    float hslideMult = robot.hslides.getMult();
                    robot.hslides.setMult(0);
                    intakeFourbar.middlePosition();
                    robot.intakeTrapdoor.spitSample(robot.intake);
                    scheduler.add(new Delay(300, () -> {intakeFourbar.middlePosition(); robot.hslides.setMult(hslideMult);}));
                } else if (turnAllowed) {
                    if (turnDirection.get() == 0) {
                        turnNeeded.set(false);
                    }

                    if (turnNeeded.getAndSet(false)) {
                        int turn = 1;
                        if (largeTurnLeft.get()) {
                            turn = -1;
                        }

                        int target = 270 + turnDeg * turn + 5 * turnDirection.get();
                        if (Math.abs(turnDeg) > 15) {
                            turnDeg = 0;
                        }
                        follower.turnTo(Math.toRadians(target));
                        scheduler.add(new Delay(300, () -> {
                            turnDirection.set(turnDirection.get() * -1);
                            turnNeeded.set(true);
                        }).setCancelation(() -> pathState != pathState1));
                        scheduler.add(new Delay(() -> robot.hslides.getCurrentPosition() > ITDConstants.HSLIDES_MAX - 5, () -> scheduler.add(new Delay(200, () -> {
                            intakeFourbar.middlePosition();
                            scheduler.add(new Delay(300, () -> {intakeFourbar.intake(); scheduler.add(new Delay(300, () -> {turnDeg += 3;
                                largeTurnLeft.set(!largeTurnLeft.get());}));}));
                        }))));
                    }
                }
            }
        }
    }

    public void dropping(PathChain next) {
        if (follower.getCurrentPath().getLastControlPoint().distanceFrom(new Point(follower.getPose())) < 1.5 && firstTime) {
            firstTime = false;
            scheduler.add(new Delay(200, () -> {
                dropInBasket();
                scheduler.add(new Delay(150, () -> {
                    nextState(next);
                    robot.vslides.retract();
                    depositionArm.resetDepoArm();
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
            scheduler.delays.add(new Delay(200, () -> {
                if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
                    robot.hslides.runToPositionAuto(hslidePos / 2, false);
                }

                intakeFourbar.intakePreloadAuto();
            }));

            if (!depo) {
                firstTime2 = false;
            }
        }

        if (firstTime2 && depo) {
            robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
            robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
            depositionArm.autoBasketDepo(turretPos, () -> firstTime1 = true);
            firstTime2 = false;
        }

        if (pathJustComplete()) {
            firstTime = false;
            scheduler.delays.addOptionalDelay(!depo, new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                if (depo) {
                    dropInBasket();
                    scheduler.add(new Delay(250, () -> {
                        robot.vslides.fullRetract();
                        depositionArm.resetDepoArm();
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(200, () -> scheduler.delays.addOptionalDelay(cycle != 1, new Delay(100, () -> {
                        intake(hslidePos);
                        Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.Yellow, () -> transfer(() -> nextState(nextMovement), false));
                        colorSensorDelay.setCancelation(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> transfer(() -> nextState(nextMovement, false), false))));
                        scheduler.add(colorSensorDelay);
                    }))));
                }
            }));
        }
    }

    public void initialPreloadCycle(float turretPos, boolean intake) {
        if (firstTime2) {
            if (intake) {
                scheduler.delays.add(new Delay(200, () -> {
                    if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
                        robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX / 2, false);
                    }

                    intakeFourbar.intakePreloadAuto();
                }));
            }

            if (!depo) {
                firstTime2 = false;
            }
        }

        if (firstTime2) {
            robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
            robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
            depositionArm.autoBasketDepo(turretPos, () -> firstTime1 = true);
            firstTime2 = false;
        }

        if (firstTime) {
            firstTime = false;
            scheduler.delays.addOptionalDelay(!depo, new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                if (depo) {
                    dropInBasket();
                    scheduler.add(new Delay(150, () -> {
                        robot.vslides.retract();
                        depositionArm.resetDepoArm();
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(200, () -> {
                        intake(ITDConstants.HSLIDES_MAX);
                        Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.Yellow, () -> transfer(this::nextState));
                        colorSensorDelay.setCancelation(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> transfer(this::nextState, false))));
                        scheduler.add(colorSensorDelay);
                    }));
                }
            }));
        }
    }

    public void initialPreloadCycle(float turretPos, Runnable action, Runnable failureAction, boolean intake) {
        if (firstTime2) {
            scheduler.add(new Delay(200, () -> {
                if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
                    robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX / 2, false);
                }

                intakeFourbar.intakePreloadAuto();
            }));

            if (!depo) {
                firstTime2 = false;
            }
        }

        if (firstTime2) {
            robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
            robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
            depositionArm.autoBasketDepo(turretPos, () -> firstTime1 = true);
            firstTime2 = false;
        }

        if (firstTime) {
            firstTime = false;
            scheduler.delays.addOptionalDelay(!depo, new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                if (depo) {
                    dropInBasket();
                    scheduler.add(new Delay(450, () -> {
                        robot.vslides.fullRetract();
                        depositionArm.resetDepoArm();
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(200, () -> {
                        intake(ITDConstants.HSLIDES_MAX);
                        Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.Yellow, () -> transfer(action, true, true));
                        colorSensorDelay.setCancelation(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> transfer(failureAction, false, true))));
                        scheduler.add(colorSensorDelay);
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
        robot.intakeTrapdoor.close();
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.vslides.startTransfer();
        intakeFourbar.transfer();
        depositionArm.transfer();
        robot.hslides.retract(() -> scheduler.add(new Delay(150, () -> {
            if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.OPEN) {
                scheduler.delays.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> {
                    robot.depoClaw.open();
                    scheduler.add(new Delay(300, () -> {
                        robot.intakeTrapdoor.open();
                        robot.depoClaw.looseClose();
                        if (useClawSwitch) {
                            Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                                robot.intake.stop();
                                scheduler.delays.add(new Delay(150, action));
                            });
                            clawDelay.setCancelation(500, () -> {intakeFourbar.intake(); robot.depoClaw.open(); scheduler.add(new Delay(150, () -> transferFailsafe(action)));});
                            scheduler.add(clawDelay);
                        } else {
                            scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
                        }
                    }));
                }));
            }
            robot.intakeTrapdoor.open();
            robot.depoClaw.looseClose();
            if (useClawSwitch) {
                Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                    robot.intake.stop();
                    scheduler.delays.add(new Delay(150, action));
                });
                clawDelay.setCancelation(500, () -> {intakeFourbar.intake(); robot.depoClaw.open(); scheduler.add(new Delay(150, () -> transferFailsafe(action)));});
                scheduler.add(clawDelay);
            } else {
                scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
            }
        })), false);
    }

    public void transfer(Runnable action, boolean useClawSwitch, boolean closeLock) {
        robot.intakeTrapdoor.close();
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.vslides.startTransfer();
        intakeFourbar.transfer();
        depositionArm.transfer();
        robot.hslides.retract(() -> scheduler.add(new Delay(150, () -> {
            if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.OPEN) {
                scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> {
                    robot.depoClaw.open();
                    scheduler.add(new Delay(300, () -> {
                        robot.intakeTrapdoor.open();
                        robot.depoClaw.looseClose();
                        if (useClawSwitch) {
                            Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                                robot.intake.stop();
                                scheduler.delays.add(new Delay(150, action));
                            });
                            clawDelay.setCancelation(500, () -> {intakeFourbar.middlePosition(); robot.intake.setPower(-0.5f); scheduler.add(new Delay(200, () -> {robot.intake.stop(); robot.depoClaw.open(); scheduler.add(new Delay(150, () -> transferFailsafe(action)));}));});
                            scheduler.add(clawDelay);
                        } else {
                            scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
                        }
                    }));
                }));
            }

            robot.intakeTrapdoor.open();
            robot.depoClaw.looseClose();
            if (useClawSwitch) {
                Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                    robot.intake.stop();
                    scheduler.delays.add(new Delay(150, action));
                });
                clawDelay.setCancelation(500, () -> {intakeFourbar.middlePosition(); robot.intake.setPower(-0.5f); scheduler.add(new Delay(200, () -> {robot.intake.stop(); robot.depoClaw.open(); scheduler.add(new Delay(150, () -> transferFailsafe(action)));}));});
                scheduler.add(clawDelay);
            } else {
                scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
            }
        })), closeLock);
    }

    public void transferSub(PathChain nextMovement) {
        //robot.vslides.startTransfer();
        intakeFourbar.transfer();
        depositionArm.transfer();

        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        scheduler.delays.add(new Delay(500, () -> {
            if (robot.intake.getPower() != 0f) {
                robot.intake.setPower(0.8f);
            }
        }));

        scheduler.delays.add(new Delay(200, () -> {robot.hslides.retract(() -> scheduler.delays.add(new Delay(150, () -> {
            Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                robot.intake.stop();
                scheduler.delays.add(new Delay(200, () -> scheduler.delays.add(new Delay(() -> follower.getCurrentTValue() >= 0.5, () -> {
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                    scheduler.add(new Delay(200, () -> intakeFourbar.middlePositionAuto()));
                    depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_2, () -> firstTime1 = false);
                }))));
            });
            clawDelay.setCancelation(500, robot.intake::stop);
            scheduler.add(clawDelay);
            robot.intakeTrapdoor.open();
            robot.depoClaw.looseClose();
        }))); nextState(nextMovement);}));
    }

    public void transferFailsafe(Runnable action) {
        robot.vslides.startTransfer();
        robot.intakeTrapdoor.close();
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        scheduler.delays.add(new Delay(500, () -> {
            if (robot.intake.getPower() != 0f) {
                robot.intake.setPower(0.8f);
            }
        }));

        double delay = 0;

        if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.OPEN) {
            delay = 250;
        }

        if (intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.TRANSFER && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE) {
            delay = 500;
        } else if (intakeFourbar.getCurrentState() == IntakeFourbar.FourbarState.INTAKE) {
            delay = 750;
        }

        scheduler.delays.add(new Delay(delay, () -> {
            scheduler.delays.add(new Delay(450, () -> {
                Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {robot.intake.stop(); action.run();});
                clawDelay.setCancelation(500, () -> {action.run(); robot.intakeTrapdoor.spitSample(robot.intake);});
                scheduler.add(clawDelay);
            }));
            robot.intakeTrapdoor.open();
        }));
    }

    private void dropInBasket() {
        scheduler.add(new Delay(50, robot.depoClaw::open));
        robot.depoTilt.sampleDepoAutoDownFinal();
    }

    private void nextState(PathChain pathChain) {
        nextState(pathChain, true);
    }

    private void nextState() {
        firstTime1 = true;
        pathState++;
        firstTime = true;
        firstTime2 = true;
        depo = true;
        turnDirection = new AtomicInteger(0);
        turnNeeded = new AtomicBoolean(false);
        iterations = new AtomicInteger();
        largeTurnLeft.set(false);
        turnDeg = 0;
        turnAllowed = false;
    }

    private void nextState(PathChain pathChain, boolean depo) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState++;
        firstTime = true;
        firstTime2 = true;
        this.depo = depo;
        turnDirection = new AtomicInteger(0);
        turnNeeded = new AtomicBoolean(false);
        iterations = new AtomicInteger();
        turnDeg = 0;
        turnAllowed = false;
        largeTurnLeft.set(false);
    }


    private void nextState(PathChain pathChain, int state) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState = state;
        firstTime = true;
        firstTime2 = true;
        turnDirection = new AtomicInteger(0);
        turnNeeded = new AtomicBoolean(false);
        iterations = new AtomicInteger();
        depo = true;
        turnAllowed = false;
        largeTurnLeft.set(false);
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
        firstTime = true;
        firstTime2 = true;
        depo = true;
        turnDeg = 0;
        turnDirection = new AtomicInteger(0);
        turnNeeded = new AtomicBoolean(false);
        iterations = new AtomicInteger();
        turnAllowed = false;
    }

    public boolean turnComplete(double target) {
        return Math.abs(follower.getPose().getHeading() - target) < 0.007;
    }

    private void subIntakeRetrial() {
        if (iterations.get() == 0) {
            iterations.set(1);
        }

        if (iterations.get() > 3) {
            return;
        }

        turnNeeded.set(true);
        turnDeg = 270 + (int) Math.pow(-1,iterations.get() + 1)*10/iterations.get();
        turnDirection.set(1);
        scheduler.add(new Delay(() -> Math.abs(robot.hslides.getCurrentPosition() - ITDConstants.HSLIDES_MAX) < 5, () -> scheduler.add(new Delay(500, () -> {
            robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/2);
            iterations.getAndIncrement();
            turnDeg = 270 + (int) Math.pow(-1,iterations.get() + 1)*10/iterations.get();
            turnNeeded.set(true);
            int pathState1 = pathState/2;
            scheduler.add(new Delay(300, () -> {robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX); scheduler.add(new Delay(500, this::subIntakeRetrial).setCancelation(() -> pathState1 != pathState));}).setCancelation(() -> pathState1 != pathState));
        }))));
    }


}
