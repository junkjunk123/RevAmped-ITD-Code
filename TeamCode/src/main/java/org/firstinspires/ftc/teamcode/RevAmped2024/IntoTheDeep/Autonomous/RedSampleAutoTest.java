package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;

@Autonomous(name = "RedSampleAutoOpMode",group = "Game")
public class RedSampleAutoTest extends OpMode {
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
    private Pose firstSampleIntake = pose(20,142.25, Math.toRadians(-23.5));
    private Pose secondSampleIntake = pose(20, 136.5, Math.toRadians(-7));
    private Pose thirdSampleIntake = pose(20, 136.5, Math.toRadians(11));
    private PathChain scorePreload, scoreFirstSample, scoreSecondSample, intakeFromSub1;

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
        robot.update();
        follower.update();
        scheduler.update();
        telemetry.update();
        autonomousPathUpdate();

        telemetry.addData("power",robot.hslides.getPower());
        telemetry.addData("lockState",robot.hslideLock.getCurrentState().name());
    }

    @Override
    public void init_loop() {
        follower.followPath(scorePreload, true);
        telemetry.addData("pose",follower.getPose());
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
                initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_1, scoreFirstSample, true);
                break;
            case 1:
                initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_2, scoreSecondSample, true);
                break;
            case 2:
                initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_3, () -> initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_4, false), () -> {}, true);
                break;
            case 3:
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
                .addPath(new Path (new BezierLine(secondSampleIntake, thirdSampleIntake)))
                .setLinearHeadingInterpolation(secondSampleIntake.getHeading(), thirdSampleIntake.getHeading(), 0.6)
                .setPathEndTimeoutConstraint(100)
                .setPathEndTranslationalConstraint(0.6)
                .build();
    }

    public Pose pose(double x, double y, double heading) {
        Pose temp = new Pose(x, y, heading);
        return MathFunctions.subtractPoses(temp, startPose);
    }

    public Pose convertBack(Pose pose) {
        return MathFunctions.addPoses(pose, startPose);
    }

    public void initialPreloadCycle(float turretPos, PathChain nextMovement, boolean intake) {
        if (firstTime2) {
            robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX, false);
            intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.MIDDLE);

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
            scheduler.delays.add(new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                if (depo) {
                    dropInBasket();
                    scheduler.add(new Delay(150, () -> {
                        robot.vslides.retract();
                        depositionArm.resetDepoArm();
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(200, () -> {
                        intake();
                        //Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None, () -> transfer(() -> nextState(nextMovement)));
                        Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None, () -> transfer(() -> nextState(nextMovement), false));
                        colorSensorDelay.setCanceler(1000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> transfer(() -> nextState(nextMovement, false), false))));
                        scheduler.add(colorSensorDelay);
                    }));
                }
            }));
        }
    }

    public void initialPreloadCycle(float turretPos, boolean intake) {
        if (firstTime2) {
            robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX, false);
            intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.MIDDLE);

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
            scheduler.delays.add(new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                if (depo) {
                    dropInBasket();
                    scheduler.add(new Delay(150, () -> {
                        robot.vslides.retract();
                        depositionArm.resetDepoArm();
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(200, () -> {
                        intake();
                        Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None, () -> transfer(this::nextState));
                        colorSensorDelay.setCanceler(1000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> transfer(this::nextState, false))));
                        scheduler.add(colorSensorDelay);
                    }));
                }
            }));
        }
    }

    public void initialPreloadCycle(float turretPos, Runnable action, Runnable failureAction, boolean intake) {
        if (firstTime2) {
            robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX, false);
            intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.MIDDLE);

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
            scheduler.delays.add(new Delay(() -> firstTime1 && robot.vslides.getCurrentPosition() >= ITDConstants.VSLIDE_BASKET_AUTO - 25, () -> {
                if (depo) {
                    dropInBasket();
                    scheduler.add(new Delay(150, () -> {
                        robot.vslides.retract();
                        depositionArm.resetDepoArm();
                        if (intake) {
                            scheduler.delays.addOptionalDelay(!depo, new Delay(100, () -> {
                                intake();
                                Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None, () -> transfer(action));
                                colorSensorDelay.setCanceler(1000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> transfer(failureAction, false))));
                                scheduler.add(colorSensorDelay);
                            }));
                        }
                    }));
                }
            }));
        }
    }

    //TODO: setPower(1f);
    public void intake() {
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.INTAKE);
        robot.intake.setPower(0.5f);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
    }

    public void transfer() {
        transfer(() -> {});
    }

    public void transfer(Runnable action) {
        transfer(action, true);
    }

    public void transfer(Runnable action, boolean useClawSwitch) {
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.vslides.startTransfer();
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.TRANSFER);
        depositionArm.transfer();
        robot.hslides.retract(() -> {
            robot.intakeTrapdoor.open();
            scheduler.add(new Delay(500, () -> {
                robot.depoClaw.looseClose();
                if (useClawSwitch) {
                    Delay clawDelay = new Delay(robot.depoClaw::hasSample, () -> {
                        robot.intake.stop();
                        scheduler.delays.add(new Delay(150, action));
                    });
                    clawDelay.setCanceler(500, this::transfer);
                    scheduler.add(clawDelay);
                } else {
                    scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
                }
            }));
        }, false);
    }

    public void dropInBasket() {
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
    }

    private void nextState(PathChain pathChain, boolean depo) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState++;
        firstTime = true;
        firstTime2 = true;
        this.depo = depo;
    }


    private void nextState(PathChain pathChain, int state) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState = state;
        firstTime = true;
        firstTime2 = true;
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
    }
}
