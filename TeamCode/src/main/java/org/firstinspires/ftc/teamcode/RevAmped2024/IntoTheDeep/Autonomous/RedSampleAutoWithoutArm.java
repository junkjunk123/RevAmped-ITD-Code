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

@Autonomous(name = "RedSampleAutoWithoutArm",group = "Game")
public class RedSampleAutoWithoutArm extends OpMode {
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
    private Pose firstSubIntake = pose(57, 94, Math.toRadians(270));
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
    }

    @Override
    public void loop() {
        robot.update();
        follower.update();
        scheduler.update();
        telemetry.update();
        autonomousPathUpdate();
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
                if (pathJustComplete()) {
                    scheduler.add(new Delay(1000, () -> {
                        pathState++;
                        follower.followPath(scoreFirstSample, true);
                    }));
                }
                break;
            case 1:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(1000, () -> {
                        pathState++;
                        follower.followPath(scoreSecondSample, true);
                    }));
                }
                break;
            case 2:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(1000, () -> {
                        pathState++;
                        follower.followPath(scoreThirdSample, true);
                    }));
                }
                break;
            case 3:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(1000, () -> {
                        pathState++;
                        follower.followPath(intakeFromSub1, true);
                    }));
                }

                break;
            case 4:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(1000, () -> {
                        pathState++;
                        follower.followPath(depoFromSub1, true);
                    }));
                }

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

    public Pose pose(double x, double y, double heading) {
        Pose temp = new Pose(x, y, heading);
        return MathFunctions.subtractPoses(temp, startPose);
    }

    private boolean pathJustComplete() {
        boolean result = !follower.isBusy() && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }
}
