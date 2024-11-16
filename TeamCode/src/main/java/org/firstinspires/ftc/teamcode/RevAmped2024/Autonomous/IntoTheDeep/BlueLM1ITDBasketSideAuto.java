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
import revAmped.components.ITDMechanisms.Intake.ITDColorSensor;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.components.ITDMechanisms.RobotRevampedITDAuto;

@Autonomous(name = "BlueLM1ITDBasketSideAuto",group = "Game")
@Disabled
public class BlueLM1ITDBasketSideAuto extends LinearOpMode {
    private RobotRevampedITDAuto robot;
    private Follower follower;
    private boolean cycling = false;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    private DelayManager delays;
    private AutonomousRobotMethods methods;

    PathChain initialSpecimenDeposit, nearYellowSampleIntake, nearYellowSampleDepo, farYellowSampleIntake,
            farYellowSampleDepo, middleYellowSampleIntake, middleYellowSampleDepo, farBlueSample, middleBlueSample,
            nearBlueSample, specimenCycleIntake, specimenCycleDepo, park_from_submersible;

    Pose startPose;
    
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
        NEAR_Blue_SAMPLE,
        MIDDLE_Blue_SAMPLE,
        FAR_Blue_SAMPLE,
        INTAKE_SPECIMEN,
        DEPOSIT_SPECIMEN,
        PARK;
    }

    private AutoState state = AutoState.START;

    public void buildPaths() {
        startPose = new Pose(8,103,0);
        Pose depositSpecimenBasketSide = new Pose(39.5,80,0);
        Pose depositSpecimenFarSide = new Pose(20.5,54,0);
        Pose intakeNearYellowSample = new Pose(12, 116.5, 0);
        Pose depositNearYellowSample = new Pose(12,116.5,135);
        Pose intakeMiddleYellowSample = new Pose(20.5,131.5,0);
        Pose depositMiddleYellowSample = new Pose(19.5,137.5,0);
        Pose intakeFarYellowSample = new Pose(21,136,Math.toRadians(10));
        Pose depositFarYellowSample = new Pose(19.5,135.5,0);
        Pose fullAxisTraversalHeadingChange = new Pose(21,22,Math.toRadians(-89.2));
        Pose intakeFarBlueSample = new Pose(21,8,Math.toRadians(350));
        Pose intakeMiddleBlueSample = new Pose(21,12.75,0);
        Pose intakeNearBlueSample = new Pose(21,24,0);
        Pose getFromHumanPlayer = new Pose(21,24,0);
        Pose park = new Pose(47, 23, 0);

        initialSpecimenDeposit = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(depositSpecimenBasketSide))))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .setPathEndTimeoutConstraint(0)
                .build();
        nearYellowSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(intakeNearYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .setPathEndTimeoutConstraint(0)
                .build();
        nearYellowSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearYellowSample), new Point(depositNearYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(135))
                .setPathEndTimeoutConstraint(0)
                .build();
        middleYellowSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositNearYellowSample), new Point(intakeMiddleYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .setPathEndTimeoutConstraint(0)
                .build();
        middleYellowSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearYellowSample), new Point(depositMiddleYellowSample))))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .setPathEndTimeoutConstraint(0)
                .build();
        farYellowSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositMiddleYellowSample), new Point(intakeFarYellowSample))))
                .setLinearHeadingInterpolation(Math.toRadians(0), intakeFarYellowSample.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        farYellowSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeFarYellowSample), new Point(depositFarYellowSample))))
                .setLinearHeadingInterpolation(Math.toRadians(0), intakeFarYellowSample.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        farBlueSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(depositFarYellowSample), new Point(fullAxisTraversalHeadingChange))))
                .setTangentHeadingInterpolation()
                .setPathEndTimeoutConstraint(0)
                .addPath(new Path(new BezierLine(new Point(fullAxisTraversalHeadingChange), new Point(intakeFarBlueSample))))
                .setLinearHeadingInterpolation(fullAxisTraversalHeadingChange.getHeading(), intakeFarBlueSample.getHeading(), 1.5)
                .setPathEndTimeoutConstraint(0)
                .build();
        middleBlueSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeFarBlueSample), new Point(intakeMiddleBlueSample))))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .setPathEndTimeoutConstraint(0)
                .build();
        nearBlueSample = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeMiddleBlueSample), new Point(intakeNearBlueSample))))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .setPathEndTimeoutConstraint(0)
                .build();
        specimenCycleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearBlueSample), new Point(getFromHumanPlayer))))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .setPathEndTimeoutConstraint(0)
                .build();
        specimenCycleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(getFromHumanPlayer), new Point(depositSpecimenFarSide))))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .setPathEndTimeoutConstraint(0)
                .build();
        park_from_submersible = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(intakeNearBlueSample), new Point(park))))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .setPathEndTimeoutConstraint(0)
                .build();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITDAuto(this, RobotRevampedITDAuto.AllianceColor.Blue);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        methods = new AutonomousRobotMethods(robot, delays);

        cycling = AllianceColorInstance.isCycling();

        robot.setBulkReadManual();

        buildPaths();

        telemetry.addData("Cycling",cycling);
        telemetry.update();

        follower.setStartingPose(startPose);

        sleep(2000);

        follower.setMaxPower(1);
        follower.followPath(nearYellowSampleIntake);
        waitForStart();

        overallTimer.reset();

        while (opModeIsActive() && !isStopRequested()) {
            robot.update();
            delays.update();
            methods.update();
            follower.update();

            switch (state) {
                case START:
                    //robot.hslides.retract();
                    state = AutoState.NEAR_YELLOW_SAMPLE_INTAKE;
                    //delays.add(new Delay(robot.hSwitch::isTouch, () -> {robot.hslides.stop(); robot.hslides.resetPosition(); robot.hslideLock.setPositionFaster(ITDConstants.HSLIDE_LOCK_DOWN);}));
                    break;
                    /*
                case INITIAL_SPECIMEN_SCORE:
                    robot.hslides.retract();
                    delays.add(new Delay(robot.hSwitch::isTouch, () -> {robot.hslides.stop(); robot.hslides.resetPosition(); robot.hslideLock.setPositionFaster(ITDConstants.HSLIDE_LOCK_DOWN);}));
                    methods.specimenDepo();
                    //robot.depoWrist.setPositionFaster(ITDConstants.DEPO_WRIST_PERPENDICULAR);

                    if (!follower.isBusy()) {
                        delays.add(new Delay(500, () -> robot.vslides.runToPosition(robot.vslides.getAveragedPosition())));
                        delays.add(new Delay(500, () -> robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN)));
                        waitTimer1.reset();
                        delays.add(new Delay(200, () -> methods.collapseFromRungDeposit()));
                        follower.followPath(nearYellowSampleIntake);
                        state = AutoState.NEAR_YELLOW_SAMPLE_INTAKE;
                    }



                    break;

                     */
                case NEAR_YELLOW_SAMPLE_INTAKE:
                    telemetry.addData("state",1);
                    telemetry.update();
                    methods.intakePresetSample();
                    delays.add(new Delay(() -> robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_UP && robot.colorSensor.getColor() == ITDColorSensor.DetectionColor.Yellow,() -> {
                            delays.add(new Delay(200,() -> {
                                methods.basketDepo();
                                follower.followPath(nearYellowSampleDepo);
                                state = AutoState.NEAR_YELLOW_SAMPLE_DEPO;
                                waitTimer1.reset();
                            }));}));

                    break;
                case NEAR_YELLOW_SAMPLE_DEPO:
                    if (!follower.isBusy()) {
                        robot.depoClaw.setPositionFaster(ITDConstants.DEPO_CLAW_OPEN);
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
                            follower.followPath(farBlueSample);
                            methods.collapseFromBasketDeposit();
                            state = AutoState.FAR_Blue_SAMPLE;
                        }
                    }

                    break;

                case FAR_Blue_SAMPLE:
                    if (follower.justNotBusy()) {
                        waitTimer1.reset();
                        methods.intakePresetSample();
                        delays.add(new Delay(() -> robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_COLLECT,() ->
                                delays.add(new Delay(200,() -> {
                                    methods.giveToHumanPlayer();
                                    delays.add(new Delay(200, () -> {
                                        methods.collapseFromBasketDeposit();
                                        follower.followPath(middleBlueSample);
                                        state = AutoState.MIDDLE_Blue_SAMPLE;
                                    }));
                                }))));
                    }

                    break;
                case MIDDLE_Blue_SAMPLE:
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
                case NEAR_Blue_SAMPLE:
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
                        if (waitTimer1.milliseconds() >= 400) {
                            methods.specimenDepo();
                            follower.followPath(specimenCycleDepo);
                            state = AutoState.DEPOSIT_SPECIMEN;
                        } else if (waitTimer1.milliseconds() >= 100) {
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