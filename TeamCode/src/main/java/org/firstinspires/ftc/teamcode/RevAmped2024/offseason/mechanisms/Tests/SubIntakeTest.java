package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.RobotRevAmpedDecodeOffSeason;

import revAmped.components.Misc.OpModeType;
import revAmped.components.Misc.RevAmpedOpMode;

@Config
@TeleOp(name = "SubIntakeTest", group = "Test")
public class SubIntakeTest extends RevAmpedOpMode {
    public RobotRevAmpedDecodeOffSeason.AllianceColor allianceColor = RobotRevAmpedDecodeOffSeason.AllianceColor.Red;
    private RobotRevAmpedDecodeOffSeason robot;
    private Limelight3A limelight;

    @Override
    public void RevAmpedInit() {
        robot = new RobotRevAmpedDecodeOffSeason(this, RobotRevAmpedDecodeOffSeason.AllianceColor.Red);
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        limelight.pipelineSwitch(9);
        limelight.setPollRateHz();
        limelight.start();
    }

    @Override
    public void RevAmpedLoop() {

    }

    @Override
    public void update() {

    }

    @Override
    public OpModeType getOpModeType() {
        return null;
    }
}
