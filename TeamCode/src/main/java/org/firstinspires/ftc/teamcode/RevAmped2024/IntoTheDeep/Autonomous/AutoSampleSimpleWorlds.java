package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Scheduler;

@Autonomous(name = "SimpleAuto",group = "Game")
public class AutoSampleSimpleWorlds extends OpMode {
    private Pose startPose = new Pose(7.5, 114, 0);
    private Pose firstSampleIntake = new Pose(17.25,127.5, Math.toRadians(-12.5));
    private Pose secondSampleIntake = new Pose(20, 133.5, Math.toRadians(-7));
    private Pose thirdSampleIntake = new Pose(20, 135.5, Math.toRadians(13));
    private Pose firstSubIntake = new Pose(59.7, 93.75, Math.toRadians(270));
    private Pose firstSubDepo = new Pose(19.3, 130.5, Math.toRadians(-26));
    private Follower follower;
    private int pathState = 0;
    private Timer timer = new Timer();
    private RobotRevampedITD robot;
    private DepositionArm depositionArm;
    private IntakeFourbar intakeFourbar;
    private PathChain scorePreload, scoreFirstSample, scoreSecondSample, scoreThirdSample, intakeFromSub1, depoFromSub1, intakeFromSub2, depoFromSub2, intakeFromSub3, depoFromSub3, intakeFromSub4, depoFromSub4, intakeFromSub5, depoFromSub5;
    private boolean firstTime = true;
    private Scheduler scheduler;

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

    public void autoPathUpdate(){
        switch (pathState){
            case 0:
                if (timer.getElapsedTime() > 400) {
                    robot.hslides.runToPositionAuto(hSlideMotor.HALF_EXTENSION, false);
                    intakeFourbar.middlePosition();
                    robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_1, () -> setPathState(1));
                }

                break;
            case 1:
                if (firstTime && !follower.isBusy()) {
                    robot.raiseVSlidesToBasket();
                    firstTime = false;
                }

                if (robot.vslides.getCurrentPosition() > ITDConstants.VSLIDE_BASKET_AUTO - 25 && timer.getElapsedTime() > 900) {
                    robot.depoClaw.open();
                    robot.depoTilt.sampleDepoAutoDownFinal();
                    setPathState(2);
                }

                break;
            case 2:

                break;
        }
    }
   public void setPathState (int state) {
        pathState = state;
        timer.resetTimer();
        firstTime = true;
   }
    @Override
    public void init() {
        scheduler = new Scheduler();
        robot = new RobotRevampedITD(this, RobotRevampedITD.OpModeType.SAMPLE_AUTO, RobotRevampedITD.AllianceColor.Red, scheduler.delays);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        depositionArm = new DepositionArm(robot, scheduler.delays);
        intakeFourbar = new IntakeFourbar(robot, scheduler.delays);

        buildPaths();

        //driver hub feedback
       // telemetry.addData("type shit");
    }

    @Override
    public void loop() {
        robot.update();
        scheduler.update();
        follower.update();
        autoPathUpdate();

        telemetry.addData("busy",follower.isBusy());
        telemetry.addData("firstTime",firstTime);
    }
    @Override
    public void start(){
        follower.followPath(scorePreload, true);
        follower.setStartingPose(startPose);
        robot.init();
    }
}
