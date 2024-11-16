package org.firstinspires.ftc.teamcode.RevAmped2024.Autonomous.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.AutonomousRobotMethods;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.ITDMechanisms.RobotRevampedITDAuto;

@Autonomous(name = "RedLM1ITDBasketSideAuto",group = "Game")
@Disabled
public class RedLM1ITDBasketSideAuto extends LinearOpMode {
    private RobotRevampedITDAuto robot;
    private Follower follower;
    private boolean cycling = false;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    DelayManager delays;
    AutonomousRobotMethods methods;

    PathChain initialSpecimenDeposit, nearYellowSampleIntake, nearYellowSampleDepo, farYellowSampleIntake,
            farYellowSampleDepo, middleYellowSampleIntake, middleYellowSampleDepo, farRedSample, middleRedSample,
            nearRedSample, specimenCycleIntake, specimenCycleDepo, park_from_submersible;

    public enum AutoState {
        NONE,
        START,
        INITIAL_SPECIMEN_SCORE,
        NEAR_YELLOW_SAMPLE_INTAKE,
        NEAR_YELLOW_SAMPLE_DEPO,
        MIDDLE_YELLOW_SAMPLE_INTAKE,
        MIDDLE_YELLOW_SAMPLE_DEPO,
        FAR_YELLOW_SAMPLE_INTAKE,
        FAR_YELLOW_SAMPLE_DEPO,
        NEAR_RED_SAMPLE,
        MIDDLE_RED_SAMPLE,
        FAR_RED_SAMPLE,
        INTAKE_SPECIMEN,
        DEPOSIT_SPECIMEN,
        PARK;
    }

    private AutoState state = AutoState.INITIAL_SPECIMEN_SCORE;

    public void buildPaths() {
        Pose startPose = new Pose(144-8,144-85,180);
        Pose depositSpecimenBasketSide = new Pose(144-20.5,144-85,Math.toRadians(180));
        Pose depositSpecimenFarSide = new Pose(144-20.5,144-57,Math.toRadians(180));
        Pose intakeNearYellowSample = new Pose(144-20.5, 144-121, Math.toRadians(180));
        Pose depositNearYellowSample = new Pose(144-17,144-130,Math.toRadians(180));
        Pose intakeMiddleYellowSample = new Pose(144-20.5,144-131.5,Math.toRadians(180));
        Pose depositMiddleYellowSample = new Pose(144-19.5,144-137.5,Math.toRadians(180));
        Pose intakeFarYellowSample = new Pose(144-21,144-136,Math.toRadians(190));
        Pose depositFarYellowSample = new Pose(144-19.5,144-135.5,Math.toRadians(180));
        Pose fullAxisTraversalHeadingChange = new Pose(144-21,144-22,Math.toRadians(-269.2));
        Pose intakeFarRedSample = new Pose(144-21,144-8,Math.toRadians(170));
        Pose intakeMiddleRedSample = new Pose(144-21,144-12.75,Math.toRadians(180));
        Pose intakeNearRedSample = new Pose(144-21,144-24,Math.toRadians(180));
        Pose getFromHumanPlayer = new Pose(144-21,144-24,Math.toRadians(180));
        Pose park = new Pose(97, 121, Math.toRadians(180));

        initialSpecimenDeposit = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(depositSpecimenBasketSide))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        nearYellowSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositSpecimenBasketSide), new Point(intakeNearYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        nearYellowSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearYellowSample), new Point(depositNearYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        middleYellowSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositNearYellowSample), new Point(intakeMiddleYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        middleYellowSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearYellowSample), new Point(depositMiddleYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        farYellowSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositMiddleYellowSample), new Point(intakeFarYellowSample))))
                .setLinearHeadingInterpolation(Math.toRadians(180), intakeFarYellowSample.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        farYellowSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeFarYellowSample), new Point(depositFarYellowSample))))
                .setLinearHeadingInterpolation(Math.toRadians(180), intakeFarYellowSample.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        farRedSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositFarYellowSample), new Point(fullAxisTraversalHeadingChange))))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(0)
                .addPath(new Path(new BezierLine(new Point(fullAxisTraversalHeadingChange), new Point(intakeFarRedSample))))
                .setLinearHeadingInterpolation(fullAxisTraversalHeadingChange.getHeading(), intakeFarRedSample.getHeading(), 1.5)
                .setPathEndTimeoutConstraint(0)
                .build();
        middleRedSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeFarRedSample), new Point(intakeMiddleRedSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        nearRedSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeMiddleRedSample), new Point(intakeNearRedSample))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        specimenCycleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearRedSample), new Point(getFromHumanPlayer))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        specimenCycleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(getFromHumanPlayer), new Point(depositSpecimenFarSide))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
        park_from_submersible = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearRedSample), new Point(park))))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setPathEndTimeoutConstraint(0)
                .build();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITDAuto(this, RobotRevampedITDAuto.AllianceColor.Red);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        methods = new AutonomousRobotMethods(robot,delays);

        cycling = AllianceColorInstance.isCycling();

        robot.setBulkReadManual();

        buildPaths();

        telemetry.addData("Cycling",cycling);
        telemetry.update();

        waitForStart();

        overallTimer.reset();

        while (opModeIsActive() && !isStopRequested()) {
            robot.update();
            delays.update();
            methods.update();
            follower.update();

            switch (state) {
                case START:
                    follower.followPath(initialSpecimenDeposit);
                    state = AutoState.INITIAL_SPECIMEN_SCORE;
                case INITIAL_SPECIMEN_SCORE:
                    methods.specimenDepo();

                    if (!follower.isBusy()) {
                        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
                        waitTimer1.reset();
                        delays.add(new Delay(200, () -> methods.collapseFromRungDeposit()));
                        follower.followPath(nearYellowSampleIntake);
                        state = AutoState.NEAR_YELLOW_SAMPLE_INTAKE;
                    }

                    break;
                case NEAR_YELLOW_SAMPLE_INTAKE:
                    if (follower.justNotBusy()) {
                        methods.intakePresetSample();
                        delays.add(new Delay(() -> robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_COLLECT,() ->
                                delays.add(new Delay(200,() -> {
                                    methods.basketDepo();
                                    follower.followPath(nearYellowSampleDepo);
                                    state = AutoState.NEAR_YELLOW_SAMPLE_DEPO;
                                }))));
                    }

                    break;
                case NEAR_YELLOW_SAMPLE_DEPO:
                    if (follower.justNotBusy()) {
                        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
                        waitTimer1.reset();
                    }

                    if (!follower.isBusy()) {
                        if (waitTimer1.milliseconds() >= 200) {
                            methods.collapseFromBasketDeposit();
                            follower.followPath(middleYellowSampleIntake);
                            state = AutoState.MIDDLE_YELLOW_SAMPLE_INTAKE;
                        }
                    }

                    break;
                case MIDDLE_YELLOW_SAMPLE_INTAKE:
                    if (follower.justNotBusy()) {
                        methods.intakePresetSample();
                        delays.add(new Delay(() -> robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_COLLECT,() ->
                                delays.add(new Delay(200,() -> {
                                    methods.basketDepo();
                                    follower.followPath(middleYellowSampleDepo);
                                    state = AutoState.MIDDLE_YELLOW_SAMPLE_DEPO;
                                }))));
                    }

                    break;
                case MIDDLE_YELLOW_SAMPLE_DEPO:
                    if (follower.justNotBusy()) {
                        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
                        waitTimer1.reset();
                    }

                    if (!follower.isBusy()) {
                        if (waitTimer1.milliseconds() >= 200) {
                            follower.followPath(farYellowSampleIntake);
                            methods.collapseFromBasketDeposit();
                            state = AutoState.FAR_YELLOW_SAMPLE_INTAKE;
                        }
                    }

                    break;
                case FAR_YELLOW_SAMPLE_INTAKE:
                    if (follower.justNotBusy()) {
                        methods.intakePresetSample();
                        delays.add(new Delay(() -> robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_COLLECT,() ->
                                delays.add(new Delay(200,() -> {
                                    methods.basketDepo();
                                    follower.followPath(farYellowSampleDepo);
                                    state = AutoState.FAR_YELLOW_SAMPLE_DEPO;
                                }))));
                    }

                    break;
                case FAR_YELLOW_SAMPLE_DEPO:
                    if (follower.justNotBusy()) {
                        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
                        waitTimer1.reset();
                    }

                    if (!follower.isBusy()) {
                        if (waitTimer1.milliseconds() >= 200) {
                            follower.followPath(farRedSample);
                            methods.collapseFromBasketDeposit();
                            state = AutoState.FAR_RED_SAMPLE;
                        }
                    }

                    break;

                case FAR_RED_SAMPLE:
                    if (follower.justNotBusy()) {
                        waitTimer1.reset();
                        methods.intakePresetSample();
                        delays.add(new Delay(() -> robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_COLLECT,() ->
                                delays.add(new Delay(200,() -> {
                                    methods.giveToHumanPlayer();
                                    delays.add(new Delay(200, () -> {
                                        methods.collapseFromBasketDeposit();
                                        follower.followPath(middleRedSample);
                                        state = AutoState.MIDDLE_RED_SAMPLE;
                                    }));
                                }))));
                    }

                    break;
                case MIDDLE_RED_SAMPLE:
                    if (follower.justNotBusy()) {
                        waitTimer1.reset();
                        methods.intakePresetSample();
                        delays.add(new Delay(() -> robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_COLLECT,() ->
                                delays.add(new Delay(200,() -> {
                                    methods.giveToHumanPlayer();
                                    delays.add(new Delay(200, () -> {
                                        methods.collapseFromBasketDeposit();
                                        state = AutoState.PARK;
                                    }));
                                }))));
                    }

                    break;
                case NEAR_RED_SAMPLE:
                    if (follower.justNotBusy()) {
                        waitTimer1.reset();
                        methods.intakePresetSample();
                        delays.add(new Delay(() -> robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_COLLECT,() ->
                                delays.add(new Delay(200,() -> {
                                    methods.giveToHumanPlayer();
                                    delays.add(new Delay(200, () -> {
                                        methods.collapseFromBasketDeposit();

                                        if (nextSpecimenCycle(overallTimer.milliseconds())) {
                                            follower.followPath(specimenCycleIntake);
                                            state = AutoState.INTAKE_SPECIMEN;
                                        } else {
                                            state = AutoState.PARK;
                                        }
                                    }));
                                }))));
                    }

                    break;

                case INTAKE_SPECIMEN:
                    methods.specimenIntake();

                    if (follower.justNotBusy()) {
                        waitTimer1.reset();
                    }

                    if (!follower.isBusy()) {
                        if (robot.depoClaw.getPositionFaster() == ITDConstants.DEPO_CLAW_CLOSED) {
                            methods.specimenDepo();
                            follower.followPath(specimenCycleDepo);
                            state = AutoState.DEPOSIT_SPECIMEN;
                        } else if (robot.clawDistanceSensor.canGrabSample()) {
                            robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_CLOSED);
                        }
                    }

                    break;
                case DEPOSIT_SPECIMEN:
                    methods.specimenDepo();

                    if (!follower.isBusy()) {
                        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
                        if (nextSpecimenCycle(overallTimer.milliseconds())) {
                            delays.add(new Delay(200, () -> methods.collapseFromRungDeposit()));
                            follower.followPath(specimenCycleIntake);
                            state = AutoState.INTAKE_SPECIMEN;
                        } else {
                            delays.add(new Delay(200, () -> methods.collapseFromRungDeposit()));
                            follower.followPath(park_from_submersible);
                            state = AutoState.PARK;
                        }
                    }

                    break;
                case PARK:
                    robot.prepareForTeleOp(follower.getPose());
            }
        }
    }

    public boolean nextSpecimenCycle(double milliseconds) {
        if (milliseconds <= 2600) {
            return true;
        }

        return false;
    }
}