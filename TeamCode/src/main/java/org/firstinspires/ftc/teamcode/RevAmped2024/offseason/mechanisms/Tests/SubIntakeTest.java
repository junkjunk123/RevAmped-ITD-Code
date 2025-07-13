package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Tests;

import android.util.Log;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.HslideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.Intake;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.IntakeWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.RobotRevAmpedDecodeOffSeason;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.Misc.OpModeType;
import revAmped.components.Misc.RevAmpedOpMode;
import revAmped.util.LimeLightStream;

@Config
@TeleOp(name = "SubIntakeTest", group = "Test")
public class SubIntakeTest extends RevAmpedOpMode {
    public RobotRevAmpedDecodeOffSeason.AllianceColor allianceColor = RobotRevAmpedDecodeOffSeason.AllianceColor.Red;
    private RobotRevAmpedDecodeOffSeason robot;
    private Limelight3A limelight;
    private LimeLightStream stream;
    private boolean detectedSample = false;
    private LLResult result;
    private Pose samplePosition = new Pose();
    private double armLengthInches = 10;

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevAmpedDecodeOffSeason(this, RobotRevAmpedDecodeOffSeason.AllianceColor.Red);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        limelight.pipelineSwitch(9);
        limelight.setPollRateHz(10);
        limelight.captureSnapshot("test");
        limelight.start();
    }

    @Override
    public void RevAmpedLoop() {
        if (detectedSample) {
            detectedSample = false;
            double turretAngle = Math.asin(samplePosition.getY() / armLengthInches);
            double wristAngle = samplePosition.getHeading();
            double hslidePosInches = samplePosition.getX() - Math.sqrt(armLengthInches * armLengthInches - samplePosition.getX() * samplePosition.getX());
            int hslidePosTicks = HslideMotor.inchesToTicks(hslidePosInches);

            Scheduler.commandBuilder()
                    .addNode(() -> {
                        robot.intakeArm().setCurrentState(IntakeArmServo.ArmState.INTAKE);
                        robot.intakeTilt().setCurrentState(IntakeTiltServo.TiltState.INTAKE);
                        robot.intakeClaw().open();
                        robot.intakeWrist().setAngleFromIntakeNeutralRad(wristAngle);
                        robot.intakeTurret().setAngleFromNeutralRad(turretAngle);
                        robot.hslides.setCurrentState(HslideMotor.HslideMotorState.OUT, hslidePosTicks);
                    })
                    .waitMillis(1000)
                    .addNode(robot.intakeClaw()::close)
                    .waitMillis(200)
                    .addNode(() -> robot.intake.setCurrentState(Intake.IntakeState.TRANSFER))
                    .build()
                    .run();
        }
    }

    @Override
    public void update() {
        result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            Log.e("sample", new Pose(result.getTx(), result.getTy()).toString());
        }

        robot.update();
    }

    @Override
    public void RevAmpedStart() {
        stream = new LimeLightStream();
        FtcDashboard.getInstance().startCameraStream(stream,30);
    }

    @Override
    public OpModeType getOpModeType() {
        return RobotRevAmpedDecodeOffSeason.OpModeType.TEST;
    }
}
