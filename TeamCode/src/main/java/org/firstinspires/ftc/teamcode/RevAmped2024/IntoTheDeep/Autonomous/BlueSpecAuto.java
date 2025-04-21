package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTurretServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AutoTeleopCommunication;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.GamepadDevices.RevAmpedGamepad;

@Config
@Autonomous(name = "BlueSpecAuto", group = "Game")
public class BlueSpecAuto extends ITDRevAmpedOpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private DepositionArm depositionArm;
    private IntakeFourbar intakeFourbar;
    private int pathState = -2;
    private int intakeZone = 0;
    private int hslideZone = 1;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = false;
    private boolean colorSensorEnabled = true;
    private int intakeState = 0;
    private final Pose startPose = new Pose(6.45, 66, 0);
    private final Pose initialSpecimenDepositPose = new Pose(37.5, 72, Math.toRadians(0));
    private final Pose firstSampleIntakePose = new Pose(26.5,45,Math.toRadians(305.5));
    private final Pose secondSampleIntakePose = new Pose(28.5,36,Math.toRadians(299.5));
    private final Pose thirdSampleIntakePose = new Pose(26.5,27,Math.toRadians(300));
    private final Pose intakeSpecPose = new Pose(15,40,Math.toRadians(30));
    private final Pose scoreControlPose1 = new Pose(20,41, Math.toRadians(30));
    private final Pose scoreControlPose2 = new Pose(28,64,Math.toRadians(30));
    private final Pose scorePose1 = new Pose(33.5,63.5,Math.toRadians(20));
    private final Pose scorePose2 = new Pose(33.5,63.5,Math.toRadians(20));
    private final Pose scorePose3 = new Pose(33.5,63.75,Math.toRadians(20));
    private final Pose scorePose4 = new Pose(33.5,63.5,Math.toRadians(20));
    private final Pose scorePose5 = new Pose(33.5,63.5,Math.toRadians(20));
    private final Pose parkPose = new Pose(10.75,30,Math.toRadians(200));
    private double stuckVelocityMax = 10;
    private RevAmpedGamepad gamepad_1;
    private ElapsedTime elapsedTime = new ElapsedTime();
    private PathChain presetScore, firstSampleIntake, firstSpecimenDeposit, secondSampleIntake, firstSpecimenIntake, secondSpecimenIntake, secondSpecimenDeposit, thirdSpecimenIntake, thirdSpecimenDeposit, thirdSampleIntake, fourthSpecimenIntake, fourthSpecimenDeposit, firstSampleDropToHumanPlayer, secondSampleDropToHumanPlayer, thirdSampleDropToHumanPlayer, fifthSpecimenIntake, fifthSpecimenDeposit, subDropToHumanPlayer, park;

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Blue, startPose);
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        depositionArm = new DepositionArm(robot, scheduler.delays, false);
        intakeFourbar = new IntakeFourbar(robot, scheduler.delays);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        AutoTeleopCommunication.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);
        buildPaths();
        follower.setStartingPose(startPose);
        robot.init();
    }

    @Override
    public void RevAmpedInitLoop() {
        gamepad_1.update();
        scheduler.update();

        if (gamepad_1.dpad_right.isPress()) {
            intakeZone += 1;
            if (intakeZone <= 0) {
                intakeZone += 6;
            }
            intakeZone %= 6;
        }

        if (gamepad_1.dpad_left.isPress()) {
            intakeZone -= 1;
            intakeZone %= 6;
        }

        if (gamepad_1.dpad_up.isPress()) {
            hslideZone += 1;
            hslideZone %= 3;
        }

        if (gamepad_1.b.isPress()) {
            gamepad_1.rumble(200);

            presetScore = follower.pathBuilder()
                    .addPath(new BezierLine(startPose, new Pose(initialSpecimenDepositPose.getX(), convertZonesToYCoordinates(intakeZone))))
                    .setConstantHeadingInterpolation(0)
                    .setNoDeceleration()
                    .setPathEndTimeoutConstraint(0)
                    .addParametricCallback(0.9, this::subIntake)
                    .build();

            scheduler.add(new Delay(300, () -> telemetry.addData("state","ready")));
        }

        telemetry.addData("Press", "gamepad1 start to initialize");
        telemetry.addData("intakeZone",intakeZone);
        telemetry.addData("hslideZone",hslideZone);
        telemetry.update();
    }

    @Override
    public void update() {
        robot.update();
        follower.update();
        telemetry.addData("colorSensor",robot.colorSensor.getColor());
        telemetry.addData("correctColor",robot.correctColor());
        telemetry.addData("pathState",pathState);
        telemetry.addData("headingError",follower.getHeadingError());
        telemetry.update();
    }

    @Override
    public void RevAmpedLoop() {
        autonomousPathUpdate();
        telemetry.update();
    }

    public void RevAmpedStart() {
        follower.followPath(presetScore, true);
        robot.depoClaw.looseClose();
        robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG - 12);
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_STRAIGHT_CLIP);
        depositionArm.specimenDepositStraightClipAuto();
        elapsedTime.reset();
        robot.hslideLock.close();
    }

    private void buildPaths() {
        presetScore = follower.pathBuilder()
                .addPath(new BezierLine(startPose, initialSpecimenDepositPose))
                .setConstantHeadingInterpolation(0)
                .setNoDeceleration()
                .setPathEndTimeoutConstraint(0)
                .build();
        subDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierLine(initialSpecimenDepositPose, firstSampleIntakePose))
                .setLinearHeadingInterpolation(firstSampleIntakePose.getHeading(), Math.toRadians(240))
                .addParametricCallback(0.75, () -> robot.hslides.runToPosition(hSlideMotor.MAX_ETENSION))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new BezierPoint(firstSampleIntakePose))
                .setConstantHeadingInterpolation(firstSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .setZeroPowerAccelerationMultiplier(3)
                .build();
        firstSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(firstSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(235))
                .setPathEndTimeoutConstraint(0)
                .setGlobalDeceleration()
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(firstSampleIntakePose, secondSampleIntakePose))
                .setConstantHeadingInterpolation(secondSampleIntakePose.getHeading())
                .setPathEndTimeoutConstraint(100)
                .setZeroPowerAccelerationMultiplier(3)
                .build();
        secondSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(secondSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(230))
                .setPathEndTimeoutConstraint(0)
                .setGlobalDeceleration()
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new BezierLine(secondSampleIntakePose, thirdSampleIntakePose))
                .setConstantHeadingInterpolation(thirdSampleIntakePose.getHeading())
                .addParametricCallback(0.75, () -> {robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX); robot.intake.setPower(1f);})
                .setPathEndTimeoutConstraint(100)
                .setZeroPowerAccelerationMultiplier(3)
                .build();
        thirdSampleDropToHumanPlayer = follower.pathBuilder()
                .addPath(new BezierPoint(thirdSampleIntakePose))
                .setConstantHeadingInterpolation(Math.toRadians(200))
                .setPathEndTimeoutConstraint(100)
                .addParametricCallback(0.5, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX))
                .setGlobalDeceleration()
                .build();
        firstSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierLine(new Point(thirdSampleIntakePose), new Point(intakeSpecPose.getX() + 10.5, intakeSpecPose.getY())))
                .setLinearHeadingInterpolation(Math.toRadians(240), Math.toRadians(45))
                .addPath(new BezierLine(new Point(intakeSpecPose.getX() + 10.5, intakeSpecPose.getY()), new Point(intakeSpecPose.getX() - 3, intakeSpecPose.getY())))
                .setConstantHeadingInterpolation(Math.toRadians(30))
                .setGlobalDeceleration()
                .setPathEndTimeoutConstraint(100)
                .build();
        firstSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose1))
                .setConstantHeadingInterpolation(Math.toRadians(23))
                .setPathEndTimeoutConstraint(0)
                .setNoDeceleration()
                .addParametricCallback(0.95, () -> {robot.depoArm.specDepoStraightClipFinal(); robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);})
                .build();
        secondSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose1, scoreControlPose2, scoreControlPose1, new Pose(intakeSpecPose.getX() - 0.5, intakeSpecPose.getY(), intakeSpecPose.getHeading())))
                .setConstantHeadingInterpolation(Math.toRadians(30))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        secondSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, scorePose2))
                .setConstantHeadingInterpolation(Math.toRadians(23))
                .setPathEndTimeoutConstraint(0)
                .setNoDeceleration()
                .addParametricCallback(0.95, () -> {robot.depoArm.specDepoStraightClipFinal(); robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);})
                .build();
        thirdSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose2, scoreControlPose2, scoreControlPose1, new Pose(intakeSpecPose.getX() + 0.5, intakeSpecPose.getY(), intakeSpecPose.getHeading())))
                .setConstantHeadingInterpolation(Math.toRadians(30))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .build();
        thirdSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, new Pose(scorePose3.getX() + 1, scorePose3.getY())))
                .setConstantHeadingInterpolation(Math.toRadians(23))
                .setPathEndTimeoutConstraint(0)
                .setNoDeceleration()
                .addParametricCallback(0.95, () -> {robot.depoArm.specDepoStraightClipFinal(); robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);})
                .build();
        fourthSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose3, scoreControlPose2, scoreControlPose1, new Pose(intakeSpecPose.getX(), intakeSpecPose.getY() - 0.5, intakeSpecPose.getHeading())))
                .setConstantHeadingInterpolation(Math.toRadians(30))
                .setPathEndTimeoutConstraint(100)
                .setZeroPowerAccelerationMultiplier(3)
                .build();
        fourthSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, new Pose(scorePose4.getX() + 1, scorePose4.getY())))
                .setConstantHeadingInterpolation(Math.toRadians(23))
                .setPathEndTimeoutConstraint(0)
                .setNoDeceleration()
                .addParametricCallback(0.95, () -> {robot.depoArm.specDepoStraightClipFinal(); robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);})
                .build();
        fifthSpecimenIntake = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose4, scoreControlPose2, scoreControlPose1, new Pose(intakeSpecPose.getX(), intakeSpecPose.getY(), intakeSpecPose.getHeading())))
                .setConstantHeadingInterpolation(Math.toRadians(30))
                .setPathEndTimeoutConstraint(100)
                .setZeroPowerAccelerationMultiplier(3)
                .build();
        fifthSpecimenDeposit = follower.pathBuilder()
                .addPath(new BezierCurve(intakeSpecPose, scoreControlPose1, scoreControlPose2, new Pose(scorePose5.getX() + 1, scorePose5.getY())))
                .setConstantHeadingInterpolation(Math.toRadians(23))
                .setPathEndTimeoutConstraint(0)
                .setNoDeceleration()
                .addParametricCallback(0.95, () -> {robot.depoArm.specDepoStraightClipFinal(); robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);})
                .build();
        park = follower.pathBuilder()
                .addPath(new BezierCurve(scorePose4, scoreControlPose2, scoreControlPose1,parkPose))
                .setConstantHeadingInterpolation(Math.toRadians(30))
                .setPathEndTimeoutConstraint(100)
                .setGlobalDeceleration()
                .setZeroPowerAccelerationMultiplier(5.5)
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case -2:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(300, () -> {
                        robot.depoClaw.open();
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        nextState(firstSampleIntake, -1);
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
            case -1:
                if (Math.abs(follower.getPose().getHeading() - firstSampleIntake.getPath(0).getHeadingGoal(1)) < 0.008 && firstTime) {
                    firstTime = false;
                    intakeSample(ITDConstants.HSLIDES_MAX);
                    Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == robot.allianceColorToDetectionColor(), () -> {nextState(firstSampleDropToHumanPlayer, 2); intakeFourbar.middlePosition();});
                    colorSensorDelay.setMaxTimeToRun(2000);
                    scheduler.add(colorSensorDelay);
                }

                break;
            case 0:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(300, () -> {
                        robot.depoClaw.open();
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        firstTime1 = false;
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                if (intakeState >= 1) {
                    checkSampleColor();
                }

                break;
            case 1:
                if (pathJustComplete()) {
                    firstTime = false;
                    Runnable nextState = () -> {
                        follower.followPath(firstSampleIntake, true);
                        robot.intake.setPower(0);
                        firstTime1 = false;
                        robot.hslides.retract();
                    };
                    outtake(nextState);
                }

                if (follower.getHeadingError() < 0.008 && !firstTime1 && firstTime2) {
                    firstTime2 = false;
                    intakeSample(ITDConstants.HSLIDES_MAX);
                    Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == robot.allianceColorToDetectionColor(), () -> {nextState(firstSampleDropToHumanPlayer); intakeFourbar.middlePosition(); robot.intake.stop();});
                    colorSensorDelay.setCancelation(2000, () -> scheduler.add(new Delay(() -> robot.vslides.getCurrentState() == vSlideMotor.VSlideState.IN, () -> nextState(secondSampleIntake, 3))));
                    scheduler.add(colorSensorDelay);
                }

                break;
            case 2:
                if (follower.getPose().getHeading() - firstSampleDropToHumanPlayer.getPath(0).getHeadingGoal(1) < 0.025 && firstTime) {
                    firstTime = false;
                    Runnable nextState = () -> {nextState(secondSampleIntake); robot.intake.setPower(0); robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/3*2);};
                    outtake(nextState);
                }

                break;
            case 3:
                if (pathJustComplete()) {
                    intakeSample(ITDConstants.HSLIDES_MAX);
                    Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == robot.allianceColorToDetectionColor(), () -> {nextState(secondSampleDropToHumanPlayer); intakeFourbar.middlePosition(); robot.intake.stop();});
                    colorSensorDelay.setMaxTimeToRun(2000);
                    scheduler.add(colorSensorDelay);
                }

                break;
            case 4:
                if (follower.getPose().getHeading() - secondSampleDropToHumanPlayer.getPath(0).getHeadingGoal(1) < 0.025 && firstTime) {
                    firstTime = false;
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    Runnable nextState = () -> {nextState(thirdSampleIntake); robot.intake.setPower(0f); scheduler.add(new Delay(200, () -> intakeFourbar.intake()));};
                    outtake(nextState);
                }

                break;
            case 5:
                if (firstTime1) {
                    firstTime1 = false;
                    scheduler.add(new Delay(() -> robot.colorSensor.getColor() == robot.allianceColorToDetectionColor(), () -> {nextState(thirdSampleDropToHumanPlayer); intakeFourbar.middlePosition(); robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/2); robot.intake.stop();}).setCancelation(() -> !firstTime));
                }

                if (pathJustComplete()) {
                    robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
                    Delay colorSensorDelay = new Delay(() -> robot.colorSensor.getColor() == robot.allianceColorToDetectionColor(), () -> {nextState(thirdSampleDropToHumanPlayer); intakeFourbar.middlePosition(); robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX/2); robot.intake.stop();});
                    colorSensorDelay.setMaxTimeToRun(2000);
                    scheduler.add(colorSensorDelay);
                }

                break;
            case 6:
                if (follower.getPose().getHeading() - thirdSampleDropToHumanPlayer.getPath(0).getHeadingGoal(1) < 0.025 && firstTime) {
                    firstTime = false;
                    Runnable nextState = () -> {nextState(firstSpecimenIntake); robot.intake.setPower(0f); intakeFourbar.transfer(); robot.hslides.retract();};
                    outtake(nextState);
                }

                break;
            case 7:
                if (pathJustComplete()) {
                    grabIntoSpecDepo(() -> nextState(firstSpecimenDeposit));
                }

                break;
            case 8:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(150, () -> {
                        robot.depoClaw.open();
                        nextState(secondSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
            case 9:
                if (pathJustComplete()) {
                    grabIntoSpecDepo(() -> nextState(secondSpecimenDeposit));
                }

                break;
            case 10:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(150, () -> {
                        robot.depoClaw.open();
                        nextState(thirdSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
            case 11:
                if (pathJustComplete()) {
                    grabIntoSpecDepo(() -> nextState(thirdSpecimenDeposit));
                }

                break;
            case 12:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(150, () -> {
                        robot.depoClaw.open();
                        nextState(fourthSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
            case 13:
                if (pathJustComplete()) {
                    grabIntoSpecDepo(() -> nextState(fourthSpecimenDeposit));
                }

                break;
            case 14:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(150, () -> {
                        robot.depoClaw.open();
                        nextState(fifthSpecimenIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
            case 15:
                if (pathJustComplete()) {
                    grabIntoSpecDepo(() -> nextState(fifthSpecimenDeposit));
                }

                break;
            case 16:
                if (pathJustComplete()) {
                    scheduler.add(new Delay(150, () -> {
                        robot.depoClaw.open();
                        nextState(park);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
                        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
                        scheduler.add(new Delay(200, this::specIntakeFromRungDepo));
                    }));
                }

                break;
            case 17:
                if (robot.colorSensor.getColor() != ITDColor.DetectionColor.None) {
                    robot.intake.stop();
                }
                break;
        }
    }

    private double convertZonesToYCoordinates(int zone) {
        return 72+(zone-3)*3.504;
    }

    private void nextState() {
        firstTime1 = true;
        pathState++;
        firstTime = true;
        firstTime2 = true;
    }

    private void nextState(PathChain pathChain) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState++;
        firstTime = true;
        firstTime2 = true;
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

    private boolean pathJustCompleteClipping() {
        boolean result = (!follower.isBusy() || (follower.getPose().getX() > 30 && follower.getVelocity().getMagnitude() < FollowerConstants.pathEndVelocityConstraint)) && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }

    private void dropInBasket() {
        scheduler.add(new Delay(50, robot.depoClaw::open));
        robot.depoTilt.sampleDepoAutoDownFinal();
    }

    public void intakeSample(int pos) {
        intakeFourbar.intakePreloadAuto();
        robot.hslides.runToPositionAuto(pos, true);
        robot.intake.setPower(1f);
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
    }

    public void clipSpec(Runnable action) {
        depositionArm.clipSpec();
        scheduler.add(new Delay(250, () -> {robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP_FINAL); action.run();}));
    }

    public void collapseFromRung() {
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);

        robot.intakeTrapdoor.close();
        intakeFourbar.middlePosition();

        scheduler.delays.addOptionalDelay(robot.depoClaw.getCurrentState() != DepoClawServo.ClawState.CLOSED, new Delay(300, () -> {
            scheduler.delays.addOptionalDelay(robot.depoWrist.getCurrentState() == DepoWristServo.WristState.TRANSFER, new Delay(200, () -> {
                robot.depoClaw.close();
                depositionArm.resetDepoArm();
                robot.vslides.retract();
            }));
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        }));
        robot.depoClaw.open();
    }

    public void collapseFromRungFirst() {
        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
        robot.intakeTrapdoor.close();
        robot.depoClaw.close();
        depositionArm.resetDepoArm();
        robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
        scheduler.add(new Delay(500, () -> robot.vslides.retract()));
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
    }

    public void outtake(Runnable action) {
        intakeFourbar.middlePosition();
        robot.intakeTrapdoor.spitSample(robot.colorSensor, robot.intake, action);
    }

    public void specIntakeFromNeutral() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_INTAKE);
        intakeFourbar.middlePosition();
        scheduler.add(new Delay(200, () -> depositionArm.specimenIntakeAuto()));
    }

    public void specIntakeFromRungDepo() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_INTAKE);
        //intakeFourbar.middlePosition();
        scheduler.add(new Delay(200, () -> depositionArm.specimenIntakeAuto(robot.depoArm::atSpecIntakeForTurret, robot.vslides::startTransfer)));
    }

    public void grabIntoSpecDepo(Runnable action) {
        robot.depoClaw.close();
        scheduler.add(new Delay(300, () -> {
            robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG);
            depositionArm.specimenDepositStraightClipAutoTurret(() -> follower.getCurrentTValue() >= 0.9 && follower.getCurrentPath().getLastControlPoint().distanceFrom(new Point(scorePose1)) < 4);
            action.run();
        }));
    }

    public void grabIntoSpecDepoRetrial(Runnable action) {
        robot.depoClaw.close();
        scheduler.add(new Delay(300, () -> {
            robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG);
            depositionArm.specimenDepositStraightClipAutoTurret(() -> follower.getCurrentTValue() >= 0.9 && follower.getCurrentPath().getLastControlPoint().distanceFrom(new Point(scorePose1)) < 4);
            action.run();
        }));
    }

    private void rungDepo() {
        robot.depoClaw.looseClose();
        robot.vslides.runToPosition(ITDConstants.VSLIDE_DOWN_CLIP);
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO_DOWN_CLIP);
        depositionArm.specimenDepositDownClip(true);
        robot.depoTurret.setCurrentState(DepoTurretServo.TurretState.AUTO_RUNG);
    }

    public void subIntake() {
        intakeState = 1;
        intakeFourbar.snipe();
        robot.intake.setPower(1f);

        if (hslideZone == 1) {
            robot.hslides.setMult(0.45f);
        } else if (hslideZone == 2) {
            scheduler.add(new Delay(() -> robot.hslides.getCurrentPosition() > ITDConstants.HSLIDES_MAX/3, () -> robot.hslides.setMult(0.45f)).setCancelation(() -> intakeState > 3));
        }

        robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
        scheduler.add(new Delay(() -> robot.hslides.getCurrentPosition() < ITDConstants.HSLIDES_MAX/6, () -> {intakeFourbar.intakeAuto(); intakeState = 2;}).setCancelation(() -> intakeState > 3));
        scheduler.add(new Delay(3500, () -> robot.hslides.retract(() -> nextState(firstSampleIntake))).setCancelation(() -> intakeState == 3));
    }

    public void checkSampleColor() {
        if (colorSensorEnabled) {
            ITDColor.DetectionColor color = robot.colorSensor.getColor();

            if (robot.allianceColorToDetectionColor() == color) {
                colorSensorEnabled = false;
                scheduler.add(new Delay(() -> !firstTime1, () -> {scheduler.add(new Delay(150, () -> {robot.intake.setPower(-0.6f); scheduler.add(new Delay(150, robot.intake::stop));})); robot.hslides.retract(() -> nextState(subDropToHumanPlayer));}));
                intakeFourbar.transfer(200);
                robot.intake.setPower(0f);
                intakeState = 3;
            } else if (color != ITDColor.DetectionColor.None) {
                colorSensorEnabled = false;
                robot.hslides.setMult(0f);

                if (intakeState == 1) {
                    robot.intakeTrapdoor.spitSample(robot.intake, () -> {
                        colorSensorEnabled = true;
                        intakeFourbar.intakeAuto();
                        scheduler.add(new Delay(200, () -> robot.hslides.setMult(0.45f)));
                    }, 1f);
                } else if (intakeState == 2) {
                    robot.intakeTrapdoor.dropSample(robot.colorSensor, robot.intake, () -> colorSensorEnabled = true);
                }
            }
        }
    }

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.SPECIMEN_AUTO;
    }
}
