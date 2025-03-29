package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.SubmersibleIntake;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColor.DetectionColor;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;

@Disabled
@Autonomous(name = "SubIntakeTestBlind", group = "Test")
public class SubIntakeTestBlind extends OpMode {
    private RobotRevampedITD robot;
    private SubmersibleIntake cameraIntake;
    private DelayManager delays;
    private boolean firstTime = true;
    private ElapsedTime overallTimer = new ElapsedTime();

    @Override
    public void init() {
        delays = new DelayManager();
        robot = new RobotRevampedITD(this, RobotRevampedITD.OpModeType.AUTO_TEST, RobotRevampedITD.AllianceColor.Blue, new Pose(), delays);
        cameraIntake = new SubmersibleIntake(delays, new Follower(hardwareMap, FConstants.class, LConstants.class), robot);
        robot.init();
    }

    @Override
    public void start() {
        cameraIntake.blindIntake();
        overallTimer.reset();
    }

    @Override
    public void loop() {
        if (firstTime) {
            DetectionColor color = robot.colorSensor.getColor();
            if (color == robot.allianceColorToDetectionColor() || color == DetectionColor.Yellow || overallTimer.milliseconds() > 29000) {
                firstTime = false;
                if (overallTimer.milliseconds() > 29000) {
                    robot.intake.setPower(-0.3f);
                    transfer();
                }
                robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
                robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
                delays.add(new Delay(400, () -> robot.intake.setPower(-0.55f)));
                transfer();
            } else if (color != DetectionColor.None) {
                robot.intakeTrapdoor.dropSample(robot.colorSensor, robot.intake);
            } else {
                cameraIntake.update();
            }
        }
    }

    private void transfer() {
        cameraIntake.stop();
        robot.depoClaw.open();
        robot.depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        robot.setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        robot.depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        robot.depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        robot.VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
        robot.intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.INTAKE);
        robot.intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.INTAKE);
        delays.add(new Delay(200,() -> robot.hslides.retract(() -> {
            delays.add(new Delay(100, () -> robot.intake.setPower(0f)));
            delays.add(new Delay(250, () -> {
                robot.depoClaw.looseClose();
                robot.setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
            }));
        })));
    }
}
