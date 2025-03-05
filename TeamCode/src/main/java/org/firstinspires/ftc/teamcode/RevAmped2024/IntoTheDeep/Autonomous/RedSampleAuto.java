package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;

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
    private Pose startPose = new Pose();
    private Pose firstSampleIntake = new Pose();
    private Pose secondSampleIntake = new Pose();
    private Pose thirdSampleIntake = new Pose();
    private Pose thirdSampleDepo = new Pose();
    private PathChain scorePreload, scoreFirstSample, scoreSecondSample, scoreThirdSample, intakeFromSub1;

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.SAMPLE_AUTO;
    }

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        depositionArm = new DepositionArm(robot, scheduler.delays, false);
        intakeFourbar = new IntakeFourbar(robot, scheduler.delays);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        follower.setStartingPose(startPose);
        buildPaths();
        robot.init();
    }

    @Override
    public void RevAmpedStart() {
        overallTimer.reset();
        follower.followPath(scorePreload);
    }

    @Override
    public void RevAmpedLoop() {
        autonomousPathUpdate();
    }

    @Override
    public void update() {
        robot.update();
        follower.update();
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
                initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_1, scoreFirstSample, true);
                break;
            case 1:
                initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_2, scoreSecondSample, true);
                break;
            case 2:
                initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_3, scoreThirdSample, true);
                break;
            case 3:
                initialPreloadCycle(ITDConstants.DEPO_TURRET_AUTO_BASKET_4, intakeFromSub1, false);
                break;
        }
    }

    public void buildPaths() {
        scorePreload = follower.pathBuilder()
                .addPath(new BezierLine(startPose, firstSampleIntake))
                .setConstantHeadingInterpolation(firstSampleIntake.getHeading())
                .addParametricCallback(0.5, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX))
                .setPathEndTimeoutConstraint(100)
                .build();
        scoreFirstSample = follower.pathBuilder()
                .addPath(new BezierLine(firstSampleIntake, secondSampleIntake))
                .setConstantHeadingInterpolation(secondSampleIntake.getHeading())
                .addParametricCallback(0.5, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX))
                .setPathEndTimeoutConstraint(100)
                .build();
        scoreSecondSample = follower.pathBuilder()
                .addPath(new BezierLine(secondSampleIntake, thirdSampleIntake))
                .setConstantHeadingInterpolation(thirdSampleIntake.getHeading())
                .addParametricCallback(0.5, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX))
                .setPathEndTimeoutConstraint(100)
                .build();
        scoreThirdSample = follower.pathBuilder()
                .addPath(new BezierLine(thirdSampleIntake, thirdSampleDepo))
                .setConstantHeadingInterpolation(thirdSampleDepo.getHeading())
                .setPathEndTimeoutConstraint(100)
                .build();
        intakeFromSub1 = follower.pathBuilder()
                .addPath(new BezierPoint(thirdSampleDepo))
                .build();
    }

    public void initialPreloadCycle(float turretPos, PathChain nextMovement, boolean intake) {
        if (firstTime2 && depo) {
            intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.MIDDLE);
            robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
            robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
            depositionArm.autoBasketDepo(turretPos, () -> firstTime1 = true);
            firstTime2 = false;
        }

        if (pathJustComplete()) {
            scheduler.delays.add(new Delay(() -> firstTime1, () -> {
                robot.depoClaw.open();

                if (depo) {
                    scheduler.add(new Delay(150, () -> {
                        robot.vslides.retract();
                        depositionArm.resetDepoArm();
                    }));
                }

                if (intake) {
                    scheduler.delays.addOptionalDelay(!depo, new Delay(200, () -> {
                        intake();
                        Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None, () -> transfer(() -> nextState(nextMovement)));
                        colorSensorDelay.setCanceler(1000, () -> transfer(() -> nextState(nextMovement, false), false));
                        scheduler.add(colorSensorDelay);
                    }));
                }
            }));
        }
    }

    public void intake() {
        intakeFourbar.setCurrentState(IntakeFourbar.FourbarState.INTAKE);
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
                        action.run();
                    });
                    clawDelay.setCanceler(500, this::transfer);
                    scheduler.add(clawDelay);
                } else {
                    scheduler.add(new Delay(250, () -> {robot.intake.stop(); action.run();}));
                }
            }));
        });
    }

    private void nextState(PathChain pathChain) {
        nextState(pathChain, true);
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
}
