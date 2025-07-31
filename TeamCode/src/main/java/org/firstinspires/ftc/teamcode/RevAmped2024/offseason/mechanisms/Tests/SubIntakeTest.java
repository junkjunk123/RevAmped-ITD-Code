package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Tests;

import android.util.Log;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.ftcontrol.panels.Panels;
import com.bylazar.ftcontrol.panels.configurables.annotations.Configurable;
import com.bylazar.ftcontrol.panels.integration.TelemetryManager;
import com.pedropathing.localization.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Depo.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.HslideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.Intake;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeTurretServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Robot;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Objects;

import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.Hardware.HwServo2;
import revAmped.components.MathUtil.MathUtil;
import revAmped.components.MathUtil.Matrix;
import revAmped.components.MathUtil.Vector3D;
import revAmped.components.Misc.Globals;
import revAmped.components.Misc.OpModeType;
import revAmped.components.Misc.RevAmpedOpMode;
import revAmped.util.LimeLightStream;

@Configurable
@TeleOp(name = "SubIntakeTest", group = "Test")
public class SubIntakeTest extends RevAmpedOpMode {
    public static Globals.AllianceColor allianceColor = Globals.AllianceColor.Red;
    private Robot robot;
    private Limelight3A limelight;
    private boolean detectedSample = false;
    private LLResult result;
    private Pose samplePosition = new Pose();
    private final double armLengthInches = 65.0/16.0;
    private TelemetryManager telemetryManager;
    private final Matrix homographyMatrix = new Matrix();
    private boolean rotateWrist = false;
    private double turretAngle;
    private double hslidePosInches;
    private double wristAngle;
    private RevAmpedGamepad gamepad_1;

    @Override
    public void RevAmpedInit() {
        robot = new Robot(this, Globals.AllianceColor.Red);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        telemetryManager = Panels.getTelemetry();

        limelight.pipelineSwitch(7);
        limelight.setPollRateHz(10);
        limelight.start();
        robot.depoArm().setCurrentState(DepoArmServo.ArmState.SPEC_INTAKE);
        robot.intake.setCurrentState(Intake.IntakeState.NEUTRAL_LOWER);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
    }

    @Override
    public void RevAmpedLoop() {
        if (detectedSample) {
            Log.e("sample", "Turret Angle: " + turretAngle + ", Wrist Angle: " + wristAngle + ", Hslide Position Ticks: " + hslidePosInches);
            telemetryManager.debug("inverseKinematicsResult", "Turret Angle: " + turretAngle + ", Wrist Angle: " + wristAngle + ", Hslide Position Ticks: " + hslidePosInches);
        }

        if (gamepad_1.a.isPress()) {
            if (rotateWrist) robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE_PERP);
            else robot.intakeWrist().setCurrentState(IntakeWristServo.WristState.INTAKE);
            robot.hslides().setCurrentState(HslideMotor.HslideMotorState.OUT, HslideMotor.inchesToTicks(hslidePosInches));
            robot.intakeTurret().intake(turretAngle);
        }
    }

    @Override
    public void update() {
        telemetryManager.debug("detectedSample",detectedSample);

        if (!detectedSample) {
            result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                List<LLResultTypes.DetectorResult> output = result.getDetectorResults();
                output.removeIf(i -> !Objects.equals(i.getClassName(), allianceColor.name().toLowerCase()));
                output.sort(Comparator.comparingDouble(LLResultTypes.DetectorResult::getConfidence));
                LLResultTypes.DetectorResult bestSample = output.get(0);
                Log.e("pose", bestSample.getTargetXPixels() + " " + bestSample.getTargetYPixels() + " " + bestSample.getClassName() + " " + bestSample.getConfidence());
                telemetryManager.debug("pose", bestSample.getTargetXPixels(), bestSample.getTargetYPixels(), bestSample.getClassName(), bestSample.getConfidence());
                double[] coords = MathUtil.homographyTransformation(homographyMatrix.getMatrix(), bestSample.getTargetXPixels(), bestSample.getTargetYPixels());
                samplePosition = new Pose(coords[0], coords[1]);
                computeWristRotation(bestSample);
                Log.e("pos", "pose: " + samplePosition.getX() + " " + samplePosition.getY());
                Log.e("wrist", String.valueOf(rotateWrist));
                telemetryManager.debug("robotPose", samplePosition.getX(), samplePosition.getY());
                telemetryManager.debug("wrist",rotateWrist);
                detectedSample = true;
                turretAngle = Math.asin(samplePosition.getY() / armLengthInches);
                wristAngle = rotateWrist? 0 : 90;
                hslidePosInches = samplePosition.getX() - Math.sqrt(armLengthInches * armLengthInches - samplePosition.getX() * samplePosition.getX());
            }
        }

        robot.update();
        telemetryManager.update(telemetry);
    }

    @Override
    public OpModeType getOpModeType() {
        return Robot.OpModeType.TEST;
    }

    @Override
    public void RevAmpedStop() {
        limelight.pause();
    }

    private void computeWristRotation(LLResultTypes.DetectorResult result) {
        List<List<Double>> corners = result.getTargetCorners();
        corners.sort(Comparator.comparingDouble(u -> u.get(0)));
        if (Math.abs(corners.get(0).get(1) - corners.get(1).get(1)) < Math.abs(corners.get(2).get(0) - corners.get(0).get(0))) rotateWrist = true;
    }
}
