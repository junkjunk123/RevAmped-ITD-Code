package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.RobotRevAmpedDecodeOffSeason;

import revAmped.components.Misc.OpModeType;
import revAmped.components.Misc.RevAmpedOpMode;
import revAmped.util.LimeLightStream;

@TeleOp(name = "LimelightDashboard", group = "Test")
public class LimelightDashboard extends RevAmpedOpMode {
    private Limelight3A limelight;

    @Override
    public void RevAmpedInit() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.start();
    }

    @Override
    public void RevAmpedStart() {
        LimeLightStream stream = new LimeLightStream();
        FtcDashboard.getInstance().startCameraStream(stream,30);
    }

    @Override
    public void RevAmpedLoop() {

    }

    @Override
    public void update() {

    }

    @Override
    public OpModeType getOpModeType() {
        return RobotRevAmpedDecodeOffSeason.OpModeType.TEST;
    }
}