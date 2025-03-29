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
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

import revAmped.components.CommandScheduler.Delay;

@Autonomous(name = "RedSampleAuto",group = "Game")
public class RedSampleAuto extends ITDRevAmpedOpMode {
    private RobotRevampedITD robot;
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
    private Pose firstSampleIntake = new Pose(17.25,127, Math.toRadians(-14.5));
    private Pose secondSampleIntake = new Pose(20, 132.5, Math.toRadians(-6.5));
    private Pose thirdSampleIntake = new Pose(20, 135.5, Math.toRadians(11));
    private Pose firstSubIntake = new Pose(58.7, 95, Math.toRadians(270));
    private Pose firstSubIntakeControlPoint = new Pose(58.5, 111.4, Math.toRadians(270));
    private Pose firstSubDepo = new Pose(19.3, 130.5, Math.toRadians(-26));
    private AtomicInteger turnDirection = new AtomicInteger(0);
    private AtomicBoolean turnNeeded = new AtomicBoolean(false);
    private AtomicInteger iterations = new AtomicInteger();
    private AtomicBoolean largeTurnLeft = new AtomicBoolean();
    private boolean turnAllowed = false;
    private boolean colorSensorEnabled = true;
    private PathChain scorePreload, scoreFirstSample, scoreSecondSample, scoreThirdSample, intakeFromSub1, depoFromSub1, intakeFromSub2, depoFromSub2, intakeFromSub3, depoFromSub3, intakeFromSub4, depoFromSub4, intakeFromSub5, depoFromSub5;
    private int turnDeg;
    private boolean stop = false;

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
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        buildPaths();

        robot.vslides.resetPosition();
        robot.hslides.resetPosition();

        follower.setStartingPose(startPose);
        robot.init();
    }

    @Override
    public void RevAmpedStart() {
        overallTimer.reset();
        robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX, false);
    }

    @Override
    public void RevAmpedLoop() {
        if (!stop && overallTimer.milliseconds() >= 30000) {
            if (pathState >= 4 && pathState % 2 == 0) {
                stop = true;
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
    }

    @Override
    public void update() {
        if (!stop) {
            robot.update();
            follower.update();
            scheduler.update();
            autonomousPathUpdate();
        } else {
            scheduler.clear();
        }
    }

    @Override
    public void RevAmpedInitLoop() {
        follower.followPath(scorePreload, true);
    }

    @Override
    public void RevAmpedStop() {
        try {
            AllianceColorInstance.setStartPose(follower.getPose());
            scheduler.clear();
            robot.close();
        } catch (Exception e) {}
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                initialPreloadCycle(1, ITDConstants.HSLIDES_MAX, ITDConstants.DEPO_TURRET_AUTO_BASKET, scoreFirstSample, true);
                break;
            case 1:
                initialPreloadCycle(2, ITDConstants.HSLIDES_MAX - 40, ITDConstants.DEPO_TURRET_AUTO_BASKET_2, scoreSecondSample, true);
                break;
            case 2:
                initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_3, () -> nextState(scoreThirdSample), () -> nextState(intakeFromSub1, 4), true);
                break;
            case 3:
                if (firstTime2) {
                    firstTime2 = false;
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    raiseVSlides(false);
                    depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_2, () -> firstTime1 = true);
                    scheduler.delays.add(new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                        dropInBasket();
                        scheduler.add(new Delay(150, () -> {
                            nextState(intakeFromSub1);
                            robot.vslides.retract();
                            depositionArm.resetDepoArmAuto();
                            intakeFourbar.edgeSampleClearing();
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
                .addPath(new BezierCurve(thirdSampleIntake, firstSubIntakeControlPoint, firstSubIntake))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(0)
                .addPath(new Path(new BezierPoint(firstSubIntake)))
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        depoFromSub1 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, firstSubIntakeControlPoint, firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        intakeFromSub2 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, firstSubIntake))
                .setTangentHeadingInterpolation()
                .addPath(new Path(new BezierPoint(firstSubIntake)))
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        depoFromSub2 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, firstSubIntakeControlPoint, firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        intakeFromSub3 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, firstSubIntake))
                .setTangentHeadingInterpolation()
                .addPath(new Path(new BezierPoint(firstSubIntake)))
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        depoFromSub3 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, firstSubIntakeControlPoint, firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        intakeFromSub4 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, firstSubIntake))
                .setTangentHeadingInterpolation()
                .addPath(new Path(new BezierPoint(firstSubIntake)))
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        depoFromSub4 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, firstSubIntakeControlPoint, firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        intakeFromSub5 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, firstSubIntake))
                .setTangentHeadingInterpolation()
                .addPath(new Path(new BezierPoint(firstSubIntake)))
                .setConstantHeadingInterpolation(Math.toRadians(270))
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
        depoFromSub5 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, firstSubIntakeControlPoint, firstSubDepo))
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
    }

    public void intakeFromSub(PathChain nextChain) {
        int pathState1 = pathState;
        if ((follower.atParametricEnd() || (follower.getPose().getY() <= firstSubIntake.getY() && follower.getPose().getX() >= firstSubIntake.getX())) && firstTime) {
            colorSensorEnabled = false;
            robot.depoClaw.open();
            turnDirection.set(0);
            turnAllowed = false;
            robot.intakeTrapdoor.close();
            firstTime = false;
            robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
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
                        colorSensorEnabled = true;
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

        if (firstTime2 && !firstTime && colorSensorEnabled) {
            DetectionColor color = robot.colorSensor.getColor();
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
                if (color != DetectionColor.None) {
                    colorSensorEnabled = false;
                    float hslideMult = robot.hslides.getMult();
                    robot.hslides.setMult(0);
                    intakeFourbar.middlePosition();
                    robot.intakeTrapdoor.dropSample(robot.colorSensor, robot.intake, () -> colorSensorEnabled = true);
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
            if (pathState != 2) {
                scheduler.add(new Delay(200, () -> {
                    dropInBasket();
                    scheduler.add(new Delay(150, () -> {
                        nextState(next);
                        robot.vslides.retract();
                        depositionArm.resetDepoArmAuto();
                    }));
                }));
            } else {
                scheduler.add(new Delay(100, () -> {
                    dropInBasket();
                    scheduler.add(new Delay(100, () -> {
                        nextState(next);
                        robot.vslides.retract();
                        depositionArm.resetDepoArmAuto();
                    }));
                }));
            }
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
            scheduler.delays.add(new Delay(450, () -> {
                if (robot.hslides.getCurrentState() != hSlideMotor.HslideState.OUT) {
                    robot.hslides.runToPositionAuto(hslidePos / 2, false);
                }

                intakeFourbar.middlePosition();
            }));

            if (depo) {
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                raiseVSlides(false);
                depositionArm.autoBasketDepo(turretPos, () -> firstTime1 = true);
            }

            firstTime2 = false;
        }

        if (pathJustComplete()) {
            firstTime = false;
            scheduler.delays.addOptionalDelay(!depo, new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                if (depo) {
                    dropInBasket();
                    scheduler.add(new Delay(250, () -> {
                        robot.vslides.retractAuto(follower);
                        depositionArm.resetDepoArmAuto();
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(200, () -> scheduler.delays.addOptionalDelay(cycle != 1, new Delay(100, () -> {
                        intake(hslidePos);
                        Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == DetectionColor.Yellow, () -> transfer(() -> nextState(nextMovement), false));
                        colorSensorDelay.setCancelation(2000, () -> transfer(() -> nextState(nextMovement, false), false));
                        scheduler.add(colorSensorDelay);
                    }))));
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
            raiseVSlides(false);
            depositionArm.autoBasketDepo(turretPos, () -> firstTime1 = true);
            firstTime2 = false;
        }

        if (firstTime) {
            firstTime = false;
            scheduler.delays.addOptionalDelay(!depo, new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                if (depo) {
                    dropInBasket();
                    scheduler.add(new Delay(450, () -> {
                        robot.vslides.retractAuto(follower);
                        depositionArm.resetDepoArmAuto();
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(500, () -> {
                        intake(ITDConstants.HSLIDES_MAX);
                        Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == DetectionColor.Yellow, () -> transfer(action, false, true));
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
        robot.hslides.retract(() -> {scheduler.add(new Delay(150, () -> {
            if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.OPEN) {
                scheduler.delays.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> {
                    robot.depoClaw.open();
                    scheduler.add(new Delay(300, () -> {
                        robot.depoClaw.looseClose();
                        if (useClawSwitch) {
                            Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                                scheduler.delays.add(new Delay(150, action));
                            });
                            clawDelay.setCancelation(500, () -> {intakeFourbar.intake(); robot.depoClaw.open(); scheduler.add(new Delay(150, () -> {action.run(); robot.intakeTrapdoor.spitSample(robot.intake);}));});
                            scheduler.add(clawDelay);
                        } else {
                            scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
                        }
                    }));
                }));
            } else {
                robot.depoClaw.looseClose();
                if (useClawSwitch) {
                    Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                        robot.intake.stop();
                        scheduler.delays.add(new Delay(150, action));
                    });
                    clawDelay.setCancelation(500, () -> {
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

    public void transfer(Runnable action, boolean useClawSwitch, boolean closeLock) {
        robot.intakeTrapdoor.close();
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.vslides.startTransfer();
        intakeFourbar.transfer();
        depositionArm.transfer();
        robot.hslides.retract(() -> {scheduler.add(new Delay(150, () -> {
            if (robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.OPEN) {
                scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> {
                    robot.depoClaw.open();
                    scheduler.add(new Delay(300, () -> {
                        robot.depoClaw.looseClose();
                        if (useClawSwitch) {
                            Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                                robot.intake.stop();
                                action.run();
                            });
                            clawDelay.setCancelation(1000, () -> {intakeFourbar.middlePosition(); robot.intake.setPower(-0.5f); scheduler.add(new Delay(200, () -> {robot.depoClaw.open(); scheduler.add(new Delay(150, () -> {action.run(); robot.intakeTrapdoor.spitSample(robot.intake);}));}));});
                            scheduler.add(clawDelay);
                        } else {
                            scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
                        }
                    }));
                }));
            } else {
                robot.depoClaw.looseClose();
                if (useClawSwitch) {
                    Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                        robot.intake.stop();
                        scheduler.delays.add(new Delay(150, action));
                    });
                    clawDelay.setCancelation(1000, () -> {
                        intakeFourbar.middlePosition();
                        robot.intake.setPower(-0.5f);
                        scheduler.add(new Delay(200, () -> {
                            robot.intake.stop();
                            robot.depoClaw.open();
                            scheduler.add(new Delay(150, () -> {
                                action.run();
                                robot.intakeTrapdoor.spitSample(robot.intake);
                            }));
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
        })); robot.intake.stop();}, closeLock);
    }

    public void transferSub(PathChain nextMovement) {
        //robot.vslides.startTransfer();
        intakeFourbar.transfer();
        depositionArm.transfer();

        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        scheduler.delays.add(new Delay(200, () -> {robot.hslides.retract(() -> {scheduler.delays.add(new Delay(150, () -> {
            /*
            Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                robot.intake.stop();
                scheduler.delays.add(new Delay(200, () -> scheduler.delays.add(new Delay(() -> follower.getCurrentTValue() >= 0.5, () -> {
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    raiseVSlides(true);
                    depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET, () -> firstTime1 = false);
                }))));
            });
            clawDelay.setCancelation(500, robot.intake::stop);

             */
            scheduler.add(new Delay(300, () -> {
                robot.intake.stop();
                scheduler.delays.add(new Delay(200, () -> scheduler.delays.add(new Delay(() -> follower.getCurrentTValue() >= 0.5, () -> {
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    raiseVSlides(true);
                    depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET, () -> firstTime1 = false);
                }))));
            }));
            robot.depoClaw.looseClose();
        })); robot.intake.stop();}); nextState(nextMovement);}));
    }

    private void dropInBasket() {
        scheduler.add(new Delay(50, robot.depoClaw::open));
        robot.depoTilt.sampleDepoAutoDownFinal();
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
        turnDirection = new AtomicInteger(0);
        turnNeeded = new AtomicBoolean(false);
        iterations = new AtomicInteger();
        largeTurnLeft.set(false);
        turnDeg = 0;
        turnAllowed = false;
    }

    private void nextState(PathChain pathChain, boolean depo) {
        colorSensorEnabled = true;
        firstTime1 = true;
        follower.followPath(pathChain, false);
        pathState++;
        firstTime = true;
        firstTime2 = true;
        this.depo = depo;
        turnDirection = new AtomicInteger(0);
        turnNeeded = new AtomicBoolean(false);
        iterations = new AtomicInteger(0);
        turnDeg = 0;
        turnAllowed = false;
        largeTurnLeft.set(false);
    }


    private void nextState(PathChain pathChain, int state) {
        colorSensorEnabled = true;
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState = state;
        firstTime = true;
        firstTime2 = true;
        turnDirection = new AtomicInteger(0);
        turnNeeded = new AtomicBoolean(false);
        iterations = new AtomicInteger(0);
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
        colorSensorEnabled = true;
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

    public void raiseVSlides(boolean lowerIntake) {
        robot.intakeTrapdoor.open();
        robot.intake.setPower(1f);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
        scheduler.delays.add(new Delay(() -> robot.vslides.getCurrentPosition() > ITDConstants.VSLIDE_MIN, () -> {
            if (lowerIntake) {
                scheduler.add(new Delay(200, robot.intake::stop));
                intakeFourbar.edgeSampleClearing();
            }
        }));
    }
}
