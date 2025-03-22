package org.firstinspires.ftc.teamcode.pedroPathing.examples;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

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

@Autonomous(name = "Triangle2", group = "Examples")
public class Triangle2 extends ITDRevAmpedOpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private IntakeFourbar intakeFourbar;
    private DepositionArm depositionArm;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = true;
    private final Pose startPose = new Pose(7.5, 114, Math.toRadians(0));
    private final Pose interPose = new Pose(20,123.25, Math.toRadians(-8));
    private final Pose endPose = new Pose(20, 136.5, Math.toRadians(-7));
    private final Pose last = new Pose(20, 136.5, Math.toRadians(11));
    private int pathState = 0;

    private PathChain first, second, third;

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.AUTO_TEST;
    }

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red, startPose);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        depositionArm = new DepositionArm(robot, scheduler.delays, false);
        intakeFourbar = new IntakeFourbar(robot.intakeArm, robot.intakeTilt, robot.intakeTrapdoor, scheduler.delays);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        buildPaths();

        robot.vslides.resetPosition();
        robot.hslides.resetPosition();

        follower.setStartingPose(startPose);
        robot.init();
        follower.followPath(first, true);
    }

    @Override
    public void RevAmpedStart() {
        robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX/2, false);
        //robot.vslides.runToPosition(ITDConstants.VSLIDE_BASKET_AUTO);
        //depositionArm.autoBasketDepo(ITDConstants.DEPO_TURRET_AUTO_BASKET_1, () -> firstTime1);
    }

    @Override
    public void RevAmpedLoop() {
        if (pathJustComplete()) {
            if (pathState == 0) {
                completeIntake(second);
            } else if (pathState == 1) {
                completeIntake(third);
            } else if (pathState == 2) {
                completeIntake(follower.pathBuilder().addPath(new BezierPoint(follower.getPose())).build());
            }
        }
    }

    public void completeIntake(PathChain nextPath) {
        firstTime = false;
        robot.intake(ITDConstants.HSLIDES_MAX);
        scheduler.add(new Delay(() -> robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None, () -> {
            robot.depoClaw.open();
            intakeFourbar.middlePosition();
            robot.intakeTrapdoor.spitSample(robot.intake);
            scheduler.add(new Delay(600, () -> {robot.hslides.retract(() -> {nextState(nextPath); robot.hslides.runToPositionAuto(ITDConstants.HSLIDES_MAX/2, false);}); robot.intake.setPower(0); intakeFourbar.transfer();}));
        }));
    }

    private void buildPaths() {
        first = follower.pathBuilder()
                .addPath(new BezierLine(new Point(startPose), new Point(interPose)))
                .setLinearHeadingInterpolation(startPose.getHeading(), interPose.getHeading(), 0.9)
                .build();
        second = follower.pathBuilder()
                .addPath(new BezierLine(new Point(startPose), new Point(endPose)))
                .setLinearHeadingInterpolation(startPose.getHeading(), endPose.getHeading())
                .build();
        third = follower.pathBuilder()
                .addPath(new BezierLine(new Point(endPose), new Point(last)))
                .setLinearHeadingInterpolation(startPose.getHeading(), last.getHeading())
                .build();
    }

    @Override
    public void update() {
        follower.update();
        robot.update();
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

    private void nextState(PathChain pathChain) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState++;
        firstTime = true;
        firstTime2 = true;
    }
}
