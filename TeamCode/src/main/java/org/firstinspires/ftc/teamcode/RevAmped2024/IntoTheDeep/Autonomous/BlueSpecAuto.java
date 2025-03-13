package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierCurve;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.PathChain;
import com.pedropathing.pathgen.Point;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbar;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.CommandScheduler.Scheduler;
import revAmped.util.Range;

@Config
@Autonomous(name = "BlueSpecAuto", group = "Game")
public class BlueSpecAuto extends OpMode {
    private Scheduler scheduler;
    private Follower follower;
    private int pathState = 0;
    private boolean firstTime = true;
    private boolean firstTime1 = true;
    private boolean firstTime2 = false;
    private final Pose startPose = pose(6.45, 66, 0);
    private final Pose initialSpecimenDepositPose = pose(30, 72, Math.toRadians(300));
    private final Pose firstSampleIntake = pose(0,0,Math.toRadians(315));
    private final Pose secondSampleIntake = pose(0,0,Math.toRadians(315));
    private final Pose thirdSampleIntake = pose(0,0,Math.toRadians(315));
    private final Pose intakeSpec = pose(6.25,78.25,Math.toRadians(45));
    private final Pose scoreControlPose1 = pose(20,41, Math.toRadians(45));
    private final Pose scoreControlPose2 = pose(28,64,Math.toRadians(45));
    private final Pose score1 = pose(36.5,60,Math.toRadians(45));
    private final Pose score2 = pose(36.5,62,Math.toRadians(45));
    private final Pose score3 = pose(36.5,64,Math.toRadians(45));
    private final Pose score4 = pose(36.5,66,Math.toRadians(45));
    private final Pose score5 = pose(36.5,68,Math.toRadians(45));
    private final Pose scoreSampleAutistic = pose(26,131,Math.toRadians(0)); //Tangential
    private final Pose scoreSample = pose(10,128.5,Math.toRadians(270));

    public Pose pose(double x, double y, double heading) {
        Pose temp = new Pose(x, y, heading);
        return MathFunctions.subtractPoses(temp, startPose);
    }

    public Pose convertBack(Pose pose) {
        return MathFunctions.addPoses(pose, startPose);
    }

    @Override
    public void init() {

    }

    @Override
    public void loop() {

    }
}
