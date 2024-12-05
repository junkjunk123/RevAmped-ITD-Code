package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierLine;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;

@Config
@Autonomous(name = "RedSampleAuto",group = "Game")
public class RedSampleAuto extends OpMode {
    @Config
    public static class RedSampleAutoCoordinates {
        public static int slidePos = 300;
        public static double startPoseX = 137.55, startPoseY = 66, startHeading = Math.PI;
        public static double initialSpecimenScoreX = 111, initialSpecimenScoreY = 66, initialSpecimenScoreHeading = Math.PI;
        public static double firstSampleX = 124, firstSampleY = 18, firstSampleHeading = Math.toRadians(163);
        public static double firstSampleDepoX = 131, firstSampleDepoY = 18.5, firstSampleDepoHeading = Math.toRadians(138);
        public static double secondSampleDepoHeading = Math.toRadians(138);
        public static double thirdSampleIntakeX = 121, thirdSampleIntakeY = 14, thirdSampleIntakeHeading = Math.toRadians(207);
        public static double secondSampleIntakeHeading = Math.toRadians(178);
    }

    private Follower follower;
    private DelayManager delays;
    private int pathState = 0;
    private PathChain presetScore, firstSampleIntake, firstSampleDepo, secondSampleIntake, secondSampleDepo, thirdSampleIntake, thirdSampleDepo;
    private RobotRevampedITD robot;
    private Pose startPose = new Pose(RedSampleAutoCoordinates.startPoseX, RedSampleAutoCoordinates.startPoseY, RedSampleAutoCoordinates.startHeading);
    private Pose initialSpecimenIntake = new Pose(RedSampleAutoCoordinates.initialSpecimenScoreX, RedSampleAutoCoordinates.initialSpecimenScoreY, RedSampleAutoCoordinates.initialSpecimenScoreHeading);
    private Pose firstSample = new Pose(RedSampleAutoCoordinates.firstSampleX, RedSampleAutoCoordinates.firstSampleY, RedSampleAutoCoordinates.firstSampleHeading);
    private Pose firstSampleDepoPosition = new Pose(RedSampleAutoCoordinates.firstSampleDepoX, RedSampleAutoCoordinates.firstSampleDepoY, RedSampleAutoCoordinates.firstSampleDepoHeading);
    private Pose secondSampleIntakePosition = new Pose(RedSampleAutoCoordinates.firstSampleDepoX - 4, RedSampleAutoCoordinates.firstSampleDepoY - 4, RedSampleAutoCoordinates.secondSampleIntakeHeading);
    private Pose thirdSampleIntakePosition = new Pose(RedSampleAutoCoordinates.thirdSampleIntakeX, RedSampleAutoCoordinates.thirdSampleIntakeY, RedSampleAutoCoordinates.thirdSampleIntakeHeading);
    private Pose secondSampleDepoPosition = new Pose(RedSampleAutoCoordinates.firstSampleDepoX + 0.75, RedSampleAutoCoordinates.firstSampleDepoY - 0.75, RedSampleAutoCoordinates.firstSampleDepoHeading);
    private boolean firstTime = true;
    private boolean firstTime1 = true;

    @Override
    public void init() {
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red, follower);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);

        robot.vslides.resetPosition();
        robot.hslides.resetPosition();

        buildPaths();
        follower.setStartingPose(startPose);

        robot.vslides.vslideInit();
        robot.hslides.hslideInit();
    }

    @Override
    public void init_loop() {
        follower.followPath(presetScore, true);
        firstTime = true;
    }

    @Override
    public void loop() {
        robot.update();
        follower.update();
        delays.update();
        autonomousPathUpdate();
        telemetry.update();
    }

    @Override
    public void stop() {
        AllianceColorInstance.setStartPose(follower.getPose());
        delays.clear();
    }

    public void buildPaths() {
        presetScore = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(initialSpecimenIntake))))
                .setConstantHeadingInterpolation(Math.PI)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(initialSpecimenIntake), new Point(firstSample))))
                .setConstantHeadingInterpolation(firstSample.getHeading())
                .setPathEndTimeoutConstraint(300)
                .setZeroPowerAccelerationMultiplier(2)
                .build();
        firstSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSample), new Point(firstSampleDepoPosition))))
                .setConstantHeadingInterpolation(RedSampleAutoCoordinates.firstSampleDepoHeading)
                .setPathEndTimeoutConstraint(0)
                .build();
        secondSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSampleDepoPosition), new Point(secondSampleIntakePosition.getX() + 4, secondSampleIntakePosition.getY(), Point.CARTESIAN))))
                .setConstantHeadingInterpolation(secondSampleIntakePosition.getHeading())
                .setPathEndTimeoutConstraint(0)
                .addPath(new Path(new BezierLine(new Point(secondSampleDepoPosition.getX() + 4, secondSampleIntakePosition.getY(),Point.CARTESIAN), new Point(secondSampleIntakePosition))))
                .setConstantHeadingInterpolation(secondSampleIntakePosition.getHeading())
                .build();
        secondSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(secondSampleIntakePosition), new Point(secondSampleDepoPosition))))
                .setConstantHeadingInterpolation(firstSampleDepoPosition.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
        thirdSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(secondSampleDepoPosition), new Point(thirdSampleIntakePosition))))
                .setConstantHeadingInterpolation(thirdSampleIntakePosition.getHeading())
                .build();
        thirdSampleDepo = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(thirdSampleIntakePosition), new Point(firstSampleDepoPosition))))
                .setConstantHeadingInterpolation(firstSampleDepoPosition.getHeading())
                .setPathEndTimeoutConstraint(0)
                .build();
    }

    public void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                if (firstTime) {
                    rungDeposition();
                }

                if (pathJustComplete(true)) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, 108/255f);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, 37/255f);
                    robot.vslides.runToPosition(200);
                    delays.add(new Delay(300, () -> {robot.depoClaw.open();}));
                    delays.add(new Delay(300, () -> {
                        nextState(firstSampleIntake,true);
                        follower.setMaxPower(0.8);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        delays.add(new Delay(200, this::collapseFromRungDeposit));
                    }));
                }

                break;
            case 1:
                if (pathJustComplete(true) && !(robot.getCycleState() == RobotRevampedITD.CycleState.HIGH_BASKET_DEPO)) {
                    follower.setMaxPower(1);
                    intakeSample();
                }

                if (firstTime1 && robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) {
                    transfer(() -> delays.add(new Delay(200, () -> nextState(firstSampleDepo,true))));
                    firstTime1 = false;
                }

                break;
            case 2:
                if (follower.isBusy() && firstTime) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(100,this::intakeSampleLess));
                }

                if (pathJustComplete(true)) {
                    highBasketDeposition(() -> {
                        retract();
                        robot.setCycleState(RobotRevampedITD.CycleState.NEUTRAL);
                        delays.add(new Delay(500, () -> nextState(secondSampleIntake,true)));
                    });
                }

                break;
            case 3:
                if (robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && firstTime) {
                    transfer(() -> delays.add(new Delay(200, () -> nextState(secondSampleDepo,true))));
                    firstTime = false;
                } else if (firstTime1) {
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    firstTime1 = false;
                }

                break;
            case 4:
                if (firstTime) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(100, this::intakeSampleLess));
                    delays.add(new Delay(() -> Math.abs(robot.vslides.getTargetPosition() - robot.vslides.getAveragedPosition()) < 20, () -> highBasketDeposition(() -> {
                        retract();
                        nextState(thirdSampleIntake, true);
                    })));
                    firstTime = false;
                }
                break;
            case 5:
                if (robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && firstTime) {
                    transfer(() -> delays.add(new Delay(200, () -> nextState(thirdSampleDepo,true))));
                    firstTime = false;
                } else if (firstTime1) {
                    robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
                    firstTime1 = false;
                }

                break;
            case 6:
                if (firstTime) {
                    robot.vslides.runToPosition(ITDConstants.VSLIDE_MAX);
                    delays.add(new Delay(() -> Math.abs(robot.vslides.getTargetPosition() - robot.vslides.getAveragedPosition()) < 20, () -> highBasketDeposition(() -> {
                        retract();
                        nextState(true);
                    })));
                    firstTime = false;
                }
                break;
        }
    }

    private void intakeSample() {
        delays.add(new Delay(100, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX, delays)));
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        robot.intake.setPower(1f);
    }

    private void intakeSampleLess() {
        delays.add(new Delay(100, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX-100, delays)));
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        robot.intake.setPower(1f);
    }

    private void rungDeposition() {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO);
        robot.vslides.runToPosition(RedSampleAutoCoordinates.slidePos);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, 156/255f);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, 145/255f);
    }

    private void collapseFromRungDeposit() {
        robot.vslides.retract();
        robot.depoClaw.close();
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
    }

    private void transfer(Runnable action) {
        robot.depoClaw.open();
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER, 164/255f);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        delays.add(new Delay(200,() -> robot.hslides.retract(() -> {
            delays.add(new Delay(250, () -> robot.intake.setPower(0f)));
            delays.add(new Delay(500, () -> {
                robot.depoClaw.looseClose();
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                action.run();
            }));
        })));
    }

    private void highBasketDeposition(Runnable action) {
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_HIGH_BASKET);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> {
            robot.depoClaw.close();
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_BASKET);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_BASKET);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.BASKET_DEPO);
            delays.add(new Delay(() -> Math.abs(robot.vslides.getAveragedPosition() - ITDConstants.VSLIDE_HIGH_BASKET) < 25, () -> {
                delays.add(new Delay(300, () -> {
                    robot.depoWrist.setCurrentState(DepoWristServo.WristState.BASKET);
                }));
                delays.add(new Delay(750, ()-> {
                    robot.depoClaw.open();
                    delays.add(new Delay(200, action));
                }));
            }));
        }));
    }

    private void retract() {
        robot.depoClaw.close();
        delays.add(new Delay(200, () -> {
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
            delays.add(new Delay(300, () -> {
                robot.vslides.retract();
            }));
        }));
    }

    private void nextState(PathChain pathChain, boolean resetFirstTime) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState++;

        if (resetFirstTime) {
            firstTime = true;
        }
    }

    private void nextState(boolean resetFirstTime) {
        firstTime1 = true;
        pathState++;

        if (resetFirstTime) {
            firstTime = true;
        }
    }

    private boolean pathJustComplete(boolean useFirstTime) {
        boolean result = !follower.isBusy() && firstTime;

        if (useFirstTime) {
            result = result && firstTime;
        }

        if (result) {
            firstTime = false;
        }

        return result;
    }
}
