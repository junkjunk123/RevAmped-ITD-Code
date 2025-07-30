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
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Robot;

import java.util.List;
import java.util.Objects;

import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.MathUtil.Matrix;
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
    private LimeLightStream stream;
    private boolean detectedSample = false;
    private LLResult result;
    private Pose samplePosition = new Pose();
    private double armLengthInches = 65.0/16.0;
    private TelemetryManager telemetryManager;
    private Matrix homographyMatrix = new Matrix();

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
    }

    @Override
    public void RevAmpedLoop() {
        if (detectedSample) {
            detectedSample = false;
            double turretAngle = Math.asin(samplePosition.getY() / armLengthInches);
            double wristAngle = samplePosition.getHeading();
            double hslidePosInches = samplePosition.getX() - Math.sqrt(armLengthInches * armLengthInches - samplePosition.getX() * samplePosition.getX());
            int hslidePosTicks = HslideMotor.inchesToTicks(hslidePosInches);

            Log.e("sample", "Turret Angle: " + turretAngle + ", Wrist Angle: " + wristAngle + ", Hslide Position Ticks: " + hslidePosTicks);
            telemetryManager.debug("inverseKinematicsResult", "Turret Angle: " + turretAngle + ", Wrist Angle: " + wristAngle + ", Hslide Position Ticks: " + hslidePosTicks);
        }
    }

    @Override
    public void update() {
        result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            List<LLResultTypes.DetectorResult> output = result.getDetectorResults();
            output.removeIf(i -> !Objects.equals(i.getClassName(), allianceColor.name().toLowerCase()));


            for (int i = 0; i < output.size(); i++) {
                Log.e("llresult", i+": " + output.get(i).getClassName());
                telemetryManager.debug("LLResult " + i, output.get(i).getClassName());

            }

            detectedSample = true;
        }

        robot.update();
        telemetryManager.update(telemetry);
    }

    @Override
    public OpModeType getOpModeType() {
        return Robot.OpModeType.TEST;
    }
}
