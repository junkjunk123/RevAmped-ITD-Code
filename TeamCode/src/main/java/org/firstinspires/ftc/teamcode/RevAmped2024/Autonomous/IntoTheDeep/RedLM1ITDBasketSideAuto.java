package org.firstinspires.ftc.teamcode.RevAmped2024.Autonomous.IntoTheDeep;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;

import revAmped.components.Delays.DelayManager;
import revAmped.components.ITDMechanisms.AutonomousRobotMethods;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.linear.util.SelectLinear;

//@Photon
@Autonomous(name = "RedLM1ITDBasketSideAuto",group = "Game")
public class RedLM1ITDBasketSideAuto extends LinearOpMode {
    private RobotRevampedITD robot;
    private Follower follower;

    private SelectLinear autoSelector;
    private boolean cycling = false;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    DelayManager delays;
    AutonomousRobotMethods methods;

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

    public void buildPaths() {}

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        follower = new Follower(hardwareMap);
        delays = new DelayManager();
        methods = new AutonomousRobotMethods(robot,delays);

        cycling = AllianceColorInstance.isCycling();

        robot.setBulkReadManual();

        telemetry.addData("Cycling",cycling);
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