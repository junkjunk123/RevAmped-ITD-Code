package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;

public class ClipVelTest extends ITDRevAmpedOpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private DepositionArm depositionArm;
    private IntakeFourbar intakeFourbar;
    private final Pose startPose = new Pose(6.45, 66, 0);
    private final Pose initialSpecimenDepositPose = new Pose(37.5, 72, Math.toRadians(0));

    @Override
    public void RevAmpedInit() {

    }

    @Override
    public void RevAmpedLoop() {

    }

    @Override
    public void update() {

    }

    @Override
    public RobotRevampedITD.OpModeType getOpModeType() {
        return null;
    }
}
