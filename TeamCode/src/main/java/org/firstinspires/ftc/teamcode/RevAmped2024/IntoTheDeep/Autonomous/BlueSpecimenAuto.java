package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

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

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

@Autonomous(name = "BlueSpecimenAuto",group = "Game")
public class BlueSpecimenAuto extends OpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private DelayManager delays;
    private int pathState = 0;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private Pose startPose = new Pose(6.45, 66, 0);
    private Pose initialSpecimenDepositPose = new Pose(33, 66, 0);
    private Pose firstSampleIntakePose = new Pose(23,23,23);
    private Pose intakeFirstSpecimenPose = new Pose(9,23,23);
    private PathChain presetScore, firstSampleIntake, firstScore, intakeFirstSpecimen;

    @Override
    public void init() {
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Blue, follower);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);

        robot.vslides.resetPosition();
        robot.hslides.resetPosition();

        buildPaths();
        follower.setStartingPose(startPose);

        robot.vslides.vslideInit();
        robot.hslides.hslideInit();
    }

    private void buildPaths() {
        presetScore = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(startPose), new Point(initialSpecimenDepositPose))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
                .build();
        firstSampleIntake = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(initialSpecimenDepositPose),new Point(firstSampleIntakePose))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .build();
        intakeFirstSpecimen = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSampleIntakePose), new Point(intakeFirstSpecimenPose))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .build();
        firstScore = follower.pathBuilder()
                .addPath(new Path(new BezierLine(new Point(firstSampleIntakePose), new Point(initialSpecimenDepositPose))))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(0)
                .setPathEndTranslationalConstraint(2)
                .setPathEndTValueConstraint(0.8)
                .build();
    }

    public void init_loop() {
        follower.setMaxPower(0.8);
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

    private void autonomousPathUpdate() {
        switch (pathState) {
            case 0:
                if (firstTime) {
                    rungDeposition(true);
                }

                if (pathJustComplete()) {
                    robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, 108/255f);
                    robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                    robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO, 37/255f);
                    robot.vslides.runToPosition(200);
                    delays.add(new Delay(300, () -> {robot.depoClaw.open();}));
                    delays.add(new Delay(300, () -> {
                        nextState(firstSampleIntake);
                        robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                        delays.add(new Delay(200, this::collapseFromRungDeposit));
                    }));
                }
            case 1:
                if (pathJustComplete() && !(robot.getCycleState() == RobotRevampedITD.CycleState.HIGH_BASKET_DEPO)) {
                    intakeSample();
                }

                if (firstTime1 && robot.colorSensor.getColor() != ITDColorSensor.DetectionColor.None && robot.getCycleState() == RobotRevampedITD.CycleState.SAMPLE_INTAKE) {
                    transfer(() -> delays.add(new Delay(200, () -> {giveToHumanPlayer(() -> {nextState(intakeFirstSpecimen);});})));
                    firstTime1 = false;
                }

                break;
            case 2:
                if (pathJustComplete()) {
                    intakeSpecimen(() -> delays.add(new Delay(300, () -> {intakeSpecimen(() -> rungDeposition(false)); nextState(firstScore);})));
                }

            case 3:
                if (pathJustComplete()) {
                    rungDeposition(false);
                    delays.add(new Delay(300, () -> {
                        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, 111/255f);
                        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL, 125/255f);
                        robot.vslides.runToPosition(200);
                        delays.add(new Delay(300, () -> {robot.depoClaw.open();}));
                        delays.add(new Delay(300, () -> {
                            nextState(firstSampleIntake);
                            follower.setMaxPower(0.8);
                            robot.VHSlide.setCurrentState(VHSlides.MGNState.NEUTRAL);
                            delays.add(new Delay(200, this::collapseFromRungDeposit));
                        }));
                    }));
                }

                break;
        }
    }

    private void rungDeposition(boolean initialScore) {
        if (robot.getCycleState() == RobotRevampedITD.CycleState.SPECIMEN_INTAKE) {
            robot.vslides.runToPosition(ITDConstants.VSLIDE_SPECIMEN_HIGH_RUNG);
            delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> {
                robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO);
            }));
        } else {

            if (initialScore) {
                robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO);
                robot.vslides.runToPosition(BlueSampleAuto.BlueSampleAutoCoordinates.slidePos);
                robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
                robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, 156 / 255f);
                robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, 145 / 255f);
            } else {
                robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_DEPO);
                robot.vslides.runToPosition(BlueSampleAuto.BlueSampleAutoCoordinates.slidePos);
                robot.VHSlide.setCurrentState(VHSlides.MGNState.RUNG_DEPO);
                robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
                robot.depoArm.setCurrentState(DepoArmServo.ArmState.HIGH_RUNG, 140 / 255f);
                robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.HIGH_RUNG, 109 / 255f);
            }
        }
    }

    private void collapseFromRungDeposit() {
        robot.vslides.retract();
        robot.depoClaw.close();
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
    }

    private void nextState(PathChain pathChain) {
        firstTime1 = true;
        follower.followPath(pathChain, true);
        pathState++;
        firstTime = true;
    }

    private void nextState(boolean resetFirstTime) {
        firstTime1 = true;
        pathState++;

        if (resetFirstTime) {
            firstTime = true;
        }
    }

    private boolean pathJustComplete() {
        boolean result = !follower.isBusy() && firstTime;

        if (result) {
            firstTime = false;
        }

        return result;
    }

    private void intakeSample() {
        delays.add(new Delay(100, () -> robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX, delays)));
        robot.setCycleState(RobotRevampedITD.CycleState.SAMPLE_INTAKE);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.INTAKE);
        robot.intake.setPower(1f);

        delays.add(new Delay(300, () -> robot.depoClaw.close()));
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

    public void giveToHumanPlayer(Runnable action) {
        robot.depoClaw.close();
        robot.setCycleState(RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN + 50);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.GIVE_TO_HUMAN_PLAYER);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.GIVE_TO_HUMAN_PLAYER);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.GIVE_TO_HUMAN_PLAYER);

            delays.add(new Delay(400, () -> {robot.depoClaw.open(); action.run();}));
        }));
    }

    public void giveToHumanPlayer() {
        robot.depoClaw.close();
        robot.setCycleState(RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER);
        robot.vslides.runToPosition(ITDConstants.VSLIDE_MIN + 50);
        delays.add(new Delay(() -> robot.vslides.getAveragedPosition() > ITDConstants.VSLIDE_MIN, () -> {
            robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            robot.depoArm.setCurrentState(DepoArmServo.ArmState.GIVE_TO_HUMAN_PLAYER);
            robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.GIVE_TO_HUMAN_PLAYER);
            robot.VHSlide.setCurrentState(VHSlides.MGNState.GIVE_TO_HUMAN_PLAYER);

            delays.add(new Delay(400, () -> {robot.depoClaw.open();}));
        }));
    }

    public void intakeSpecimen(Runnable action) {
        robot.setCycleState(RobotRevampedITD.CycleState.SPECIMEN_INTAKE);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.SPECIMEN_INTAKE);
        robot.setSpecimen(true);
        robot.intakeFlipper.setCurrentState(IntakeFlipperServo.IntakeFlipperState.TRANSFER);
        robot.vslides.retract();

        delays.add(new Delay(300, () -> {robot.depoClaw.close(); action.run();}));
    }


}
