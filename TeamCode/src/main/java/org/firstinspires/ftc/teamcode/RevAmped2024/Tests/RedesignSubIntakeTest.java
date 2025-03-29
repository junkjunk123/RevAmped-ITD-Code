package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.ITDRevAmpedGamepad;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDWebcamNew;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;

@Autonomous(name = "WebcamIntakeTest",group = "Test")
public class RedesignSubIntakeTest extends ITDRevAmpedOpMode {
    private ITDWebcamNew limelight;
    private RobotRevampedITD robot;
    private Follower follower;
    private PathChain initialDriveForward;
    private final Pose startPose = new Pose(-23.5, 0, Math.toRadians(0));
    private int pathState = 0;
    private ITDWebcamNew.DetectionTarget detectionTarget = ITDWebcamNew.DetectionTarget.YELLOW;
    private ITDRevAmpedGamepad gamepad_1;
    private boolean specimen = false;

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return RobotRevampedITD.OpModeType.AUTO_TEST;
    }

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevampedITD(this);
        limelight = new ITDWebcamNew(hardwareMap, "limelight");
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        gamepad_1 = new ITDRevAmpedGamepad(gamepad1);
        follower.setStartingPose(startPose);

        initialDriveForward = follower.pathBuilder()
                .addPath(new BezierLine(startPose, new Pose()))
                .setConstantHeadingInterpolation(0)
                .setPathEndTimeoutConstraint(100)
                .build();

        follower.followPath(initialDriveForward);
    }

    @Override
    public void RevAmpedInitLoop() {
        gamepad_1.update();
        telemetry.update();

        if (gamepad_1.a.isPress()) {
            detectionTarget = ITDWebcamNew.DetectionTarget.YELLOW;
        }

        if (gamepad_1.b.isPress()) {
            detectionTarget = ITDWebcamNew.DetectionTarget.RED;
        }

        if (gamepad_1.x.isPress()) {
            detectionTarget = ITDWebcamNew.DetectionTarget.BLUE;
        }

        if (gamepad_1.y.isPress()) {
            specimen = !specimen;
        }

        telemetry.addData("detectionTarget",detectionTarget.name());
        telemetry.addData("specimen",specimen);
    }

    @Override
    public void RevAmpedLoop() {
        switch (pathState) {
            case 0:
                scheduler.run(() -> scheduler.add(new Delay(follower::atParametricEnd, () -> {
                    limelight.start(ITDWebcamNew.DetectionTarget.YELLOW, specimen);
                    telemetry.addData("llState", "started");
                })), () -> pathState != 0);

                if (limelight.isActive()) {
                    Pose currentPose = follower.getPose();
                    limelight.updateTargetSample(currentPose, currentPose.getX() - 6.25, currentPose.getX() + 6.25);
                    Point correctivePoint = limelight.getTargetSample();

                    if (correctivePoint != null) {
                        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.MIDDLE);
                        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.EDGE_SAMPLES);
                        robot.hslides.runToInches(correctivePoint.getY() - 1);
                        pathState++;
                        limelight.pause();

                        PathChain goToSample;

                        if (specimen) {
                            goToSample = follower.pathBuilder()
                                    .addPath(new BezierPoint(new Point(currentPose.getX(), currentPose.getY() + correctivePoint.getX())))
                                    .setConstantHeadingInterpolation(currentPose.getHeading())
                                    .build();
                        } else {
                            goToSample = follower.pathBuilder()
                                    .addPath(new BezierPoint(new Point(currentPose.getX() + correctivePoint.getX(), correctivePoint.getX())))
                                    .setConstantHeadingInterpolation(currentPose.getHeading())
                                    .build();
                        }

                        follower.followPath(goToSample);
                    }
                }

                break;
            case 1:
                if (robot.hslides.getCurrentPosition() - robot.hslides.getTargetPosition() < 5 && follower.getTranslationalError().getMagnitude() < 1) {
                    scheduler.run(() -> {
                        robot.intake.setPower(1f);
                        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.INTAKE);
                        scheduler.add(new Delay(() -> robot.colorSensor.getColor() == limelight.targetColorToDetectionColor(), () -> {
                            robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
                            robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
                            robot.intakeTrapdoor.close();
                            robot.hslides.retract();
                            scheduler.add(new Delay(500, () -> robot.intake.setPower(-0.4f)));
                            pathState++;
                            stop();
                        }));
                    }, () -> pathState != 1);
                }

                break;
        }
    }

    @Override
    public void update() {
        robot.update();
        limelight.update();
        follower.update();
        telemetry.update();
    }
}
