package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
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
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideLockServo;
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
    AtomicInteger turnDirection = new AtomicInteger(0);
    AtomicBoolean turnNeeded = new AtomicBoolean(false);
    AtomicInteger iterations = new AtomicInteger();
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
                initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_3, () -> nextState(scoreThirdSample), () -> {}, true);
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
                .setLinearHeadingInterpolation(startPose.getHeading(), firstSampleIntake.getHeading(), 0.6)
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
                .setConstantHeadingInterpolation(secondSampleIntake.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        intakeFromSub1 = follower.pathBuilder()
                .addPath(new BezierCurve(secondSampleIntake, firstSubIntakeControlPoint, firstSubIntake))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(0)
                .setPathEndTimeoutConstraint(100)
                .build();
        depoFromSub1 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubIntake, firstSubIntakeControlPoint, firstSubDepo))
                .addParametricCallback(0.5, () -> {
                    scheduler.add(new Delay(() -> !firstTime2, () -> {
                        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                        robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                        depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_2, () -> firstTime1 = true);
                    }));
                })
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .build();
        intakeFromSub2 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, new Pose(firstSubIntake.getX() + 1.75, firstSubIntake.getY(), firstSubIntake.getHeading())))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(100)
                .build();
        depoFromSub2 = follower.pathBuilder()
                .addPath(new BezierCurve(new Pose(firstSubIntake.getX() + 1.75, firstSubIntake.getY(), firstSubIntake.getHeading()),
                        new Pose(firstSubIntake.getX() + 3.75, firstSubIntakeControlPoint.getY(), firstSubDepo.getHeading()), firstSubDepo))
                .addParametricCallback(0.5, () -> {
                    scheduler.add(new Delay(() -> !firstTime2, () -> {
                        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                        robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                        depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_2, () -> firstTime1 = true);
                    }));
                })
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .build();
        intakeFromSub3 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, new Pose(firstSubIntake.getX() + 3.5, firstSubIntake.getY(), firstSubIntake.getHeading())))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(100)
                .build();
        depoFromSub3 = follower.pathBuilder()
                .addPath(new BezierCurve(new Pose(firstSubIntake.getX() + 3.5, firstSubIntake.getY(), firstSubIntake.getHeading()),
                        new Pose(firstSubIntake.getX() + 5.5, firstSubIntakeControlPoint.getY(), firstSubDepo.getHeading()), firstSubDepo))
                .addParametricCallback(0.5, () -> {
                    scheduler.add(new Delay(() -> !firstTime2, () -> {
                        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                        robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                        depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_2, () -> firstTime1 = true);
                    }));
                })
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .build();
        intakeFromSub4 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, new Pose(firstSubIntake.getX() + 5.25, firstSubIntake.getY(), firstSubIntake.getHeading())))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(100)
                .build();
        depoFromSub4 = follower.pathBuilder()
                .addPath(new BezierCurve(new Pose(firstSubIntake.getX() + 5.25, firstSubIntake.getY(), firstSubIntake.getHeading()),
                        new Pose(firstSubIntake.getX() + 7.25, firstSubIntakeControlPoint.getY(), firstSubDepo.getHeading()), firstSubDepo))
                .addParametricCallback(0.5, () -> {
                    scheduler.add(new Delay(() -> !firstTime2, () -> {
                        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                        robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                        depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_2, () -> firstTime1 = true);
                    }));
                })
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .build();
        intakeFromSub5 = follower.pathBuilder()
                .addPath(new BezierCurve(firstSubDepo, firstSubIntakeControlPoint, new Pose(firstSubIntake.getX() + 7, firstSubIntake.getY(), firstSubIntake.getHeading())))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(100)
                .build();
        depoFromSub5 = follower.pathBuilder()
                .addPath(new BezierCurve(new Pose(firstSubIntake.getX() + 7, firstSubIntake.getY(), firstSubIntake.getHeading()),
                        new Pose(firstSubIntake.getX() + 9, firstSubIntakeControlPoint.getY(), firstSubDepo.getHeading()), firstSubDepo))
                .addParametricCallback(0.5, () -> {
                    scheduler.add(new Delay(() -> !firstTime2, () -> {
                        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                        robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
                        depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_2, () -> firstTime1 = true);
                    }));
                })
                .setReversed(true)
                .setPathEndTimeoutConstraint(100)
                .build();
    }

    public void intakeFromSub(PathChain nextChain) {
        if (follower.atParametricEnd()) {
            robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
            intakeFourbar.edgeSamplesAuto();
            robot.intake.setPower(-0.8f);
            scheduler.add(new Delay(150, () -> {
                robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/4);
                scheduler.add(new Delay(() -> Math.abs(robot.hslides.getCurrentPosition() - ITDConstants.HSLIDES_MAX/4) < 8, () -> {
                    intakeFourbar.intakeAuto();
                    scheduler.add(new Delay(100, () -> {
                        robot.intake.setPower(1f);
                        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                        scheduler.add(new Delay(() -> robot.hslides.closeEnough(10), () -> scheduler.add(new Delay(500, this::subIntakeRetrial))));
                    }));
                }));
            }));
        }

        if (robot.correctColor() && firstTime2) {
            robot.intakeTrapdoor.close();
            firstTime2 = false;
            scheduler.clear();
            scheduler.delays.addOptionalDelay(turnDeg == 0, new Delay(250, () -> scheduler.add(new Delay(250, () -> {
                transferSub(() -> nextState(nextChain), true);
                robot.intake.setPower(-0.5f);
            }))));

            if (turnDeg != 0) {
                turnDeg = 0;
                follower.turnTo(Math.toRadians(270));
            }
        } else if (turnDirection.get() != 0 && !firstTime) {
            int target = turnDeg + 5*turnDirection.get();
            follower.turnTo(Math.toRadians(target));
            scheduler.add(new Delay(() -> turnComplete(target), () -> turnDirection.getAndUpdate(x -> -1*x)));
        }
    }

    public void dropping(PathChain next) {
        if (pathJustComplete()) {
            scheduler.delays.add(new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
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
                    scheduler.add(new Delay(150, () -> {
                        robot.vslides.retract();
                        depositionArm.resetDepoArm();
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(200, () -> scheduler.delays.addOptionalDelay(cycle != 1, new Delay(100, () -> {
                        intake(hslidePos);
                        Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.Yellow, () -> transfer(() -> nextState(nextMovement), false));
                        colorSensorDelay.setCanceler(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> transfer(() -> nextState(nextMovement, false), false))));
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
                        colorSensorDelay.setCanceler(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> transfer(this::nextState, false))));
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
                    scheduler.add(new Delay(150, () -> {
                        robot.vslides.retract();
                        depositionArm.resetDepoArm();
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(200, () -> {
                        intake(ITDConstants.HSLIDES_MAX);
                        Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.Yellow, () -> transfer(action, true, true));
                        colorSensorDelay.setCanceler(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> transfer(failureAction, false, true))));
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
            robot.intakeTrapdoor.open();
            robot.depoClaw.looseClose();
            if (useClawSwitch) {
                Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                    robot.intake.stop();
                    scheduler.delays.add(new Delay(150, action));
                });
                clawDelay.setCanceler(500, () -> {intakeFourbar.intake(); robot.depoClaw.open(); scheduler.add(new Delay(150, () -> transferFailsafe(action)));});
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
            robot.intakeTrapdoor.open();
            robot.depoClaw.looseClose();
            if (useClawSwitch) {
                Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                    robot.intake.stop();
                    scheduler.delays.add(new Delay(150, action));
                });
                clawDelay.setCanceler(500, () -> {intakeFourbar.intake(); scheduler.add(new Delay(200, () -> {robot.depoClaw.open(); scheduler.add(new Delay(150, () -> transferFailsafe(action)));}));});
                scheduler.add(clawDelay);
            } else {
                scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
            }
        })), closeLock);
    }

    public void transferSub(Runnable action, boolean useClawSwitch) {
        robot.vslides.startTransfer();
        robot.intakeTrapdoor.close();

        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        scheduler.delays.add(new Delay(500, () -> {
            if (robot.intake.getPower() != 0f) {
                robot.intake.setPower(0.8f);
            }
        }));

        if (robot.hslideLock.getCurrentState() == hSlideLockServo.LockState.DOWN) {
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
                    if (useClawSwitch) {
                        Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                            robot.intake.stop();
                        });
                        clawDelay.setCanceler(500, () -> {robot.depoClaw.open(); scheduler.add(new Delay(150, this::transfer));});
                        scheduler.add(clawDelay);
                    } else {
                        scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
                    }
                }));
                robot.intakeTrapdoor.open();
            }));
        } else {
            scheduler.delays.addOptionalDelay(intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.INTAKE && intakeFourbar.getCurrentState() != IntakeFourbar.FourbarState.EDGE_SAMPLES, new Delay(200, () -> robot.hslides.retract(() -> {scheduler.delays.add(new Delay(150, () -> {
                if (useClawSwitch) {
                    Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                        robot.intake.stop();
                        firstTime2 = false;
                    });
                    clawDelay.setCanceler(500, () -> {robot.depoClaw.open(); scheduler.add(new Delay(150, this::transfer));});
                    scheduler.add(clawDelay);
                } else {
                    scheduler.add(new Delay(250, () -> {
                        robot.intake.stop();
                        firstTime2 = false;
                    }));
                }
                robot.intakeTrapdoor.open();
            }));
                action.run();
            })));
        }

        intakeFourbar.transfer();

        depositionArm.transfer();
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
                clawDelay.setCanceler(500, () -> {robot.depoClaw.open(); scheduler.add(new Delay(150, () -> transferFailsafe(action)));});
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
        turnDeg = 0;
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
    }

    public boolean turnComplete(double target) {
        return Math.abs(follower.getPose().getHeading() - target) < 0.007;
    }

    private void subIntakeRetrial() {
        scheduler.add(new Delay(() -> Math.abs(robot.hslides.getCurrentPosition() - ITDConstants.HSLIDES_MAX) < 5, () -> scheduler.add(new Delay(500, () -> {
            robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/2);
            iterations.getAndIncrement();
            turnDeg = 270 + (int) Math.pow(-1,iterations.get() + 1)*10/iterations.get();
            scheduler.add(new Delay(() -> turnComplete(turnDeg), () -> {robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX); scheduler.add(new Delay(500, this::subIntakeRetrial));}));
        }))));
    }
}
