package org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.BezierCurve;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;

import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.linear.util.SelectLinear;

//@Photon
@Autonomous(name = "BlueLM0ITDBasketSideAuto",group = "Game")
public class BlueLM0ITDBasketSideAuto extends LinearOpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private SelectLinear autoSelector;
    private boolean cycling = false;
    private String basketDeposit;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    public enum AutoState {
        SPECIMEN_SCORE,
        FIRST_SAMPLE_INTAKE,
        FIRST_SAMPLE_DEPO,
        SECOND_SAMPLE_INTAKE,
        SECOND_SAMPLE_DEPO,
        THIRD_SAMPLE_INTAKE,
        THIRD_SAMPLE_DEPO,
        FOURTH_SAMPLE_INTAKE,
        FOURTH_SAMPLE_TO_SPECIMEN,
        FIFTH_SAMPLE_INTAKE,
        FIFTH_SAMPLE_TO_SPECIMEN,
        SIXTH_SAMPLE_INTAKE,
        SIXTH_SAMPLE_TO_SPECIMEN,
        SUBMERSIBLE_CYCLE_INTAKE_WITHOUT_WEBCAM,
        SUBMERSIBLE_CYCLE_INTAKE_WITH_WEBCAM,
        SUBMERSIBLE_CYCLE_DEPO,
        PARK;
    }

    private AutoState state = AutoState.SPECIMEN_SCORE;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Blue);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);
        follower = new Follower(hardwareMap);
        autoSelector = new SelectLinear(this);

        cycling = autoSelector.selectSkipCycle();
        basketDeposit = autoSelector.selectScoring();

        robot.setBulkReadManual();

        telemetry.addData("Cycling",cycling);
        telemetry.addData("BasketDeposit",basketDeposit);
        telemetry.update();

        waitForStart();

        overallTimer.reset();

        while (opModeIsActive() && !isStopRequested()) {
            robot.clearBulkCache();
            follower.update();

            switch (state) {
                case SPECIMEN_SCORE:
                    state = AutoState.SUBMERSIBLE_CYCLE_DEPO;
                    break;
                case SUBMERSIBLE_CYCLE_DEPO:
                    break;
                case FIRST_SAMPLE_INTAKE:
                    break;
                case FIRST_SAMPLE_DEPO:
                    break;
                case SECOND_SAMPLE_INTAKE:
                    break;
                case SECOND_SAMPLE_DEPO:
                    break;
                case THIRD_SAMPLE_INTAKE:
                    break;
                case THIRD_SAMPLE_DEPO:
                    break;
                case PARK:
                    if (follower.atParametricEnd()) {
                        robot.prepareForTeleOp(follower.getPose());
                    }
            }
        }
    }
}