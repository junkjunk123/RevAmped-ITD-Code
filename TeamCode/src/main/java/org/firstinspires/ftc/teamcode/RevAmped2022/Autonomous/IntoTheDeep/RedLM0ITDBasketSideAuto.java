package org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous.IntoTheDeep;

import com.outoftheboxrobotics.photoncore.Photon;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous.IntoTheDeep.Utils.AutoUpdater;
import org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;

import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.linear.util.SelectLinear;

//@Photon
@Autonomous(name = "RedLM0ITDBasketSideAuto",group = "Game")
public class RedLM0ITDBasketSideAuto extends LinearOpMode {
    private RobotRevampedITD robot;
    private Follower follower;
    private AutoUpdater updater;

    private SelectLinear autoSelector;
    private boolean cycling = false;
    private String basketDeposit;

    ElapsedTime overallTimer = new ElapsedTime();
    ElapsedTime waitTimer1 = new ElapsedTime();

    private AutoUpdater.AutoState state = AutoUpdater.AutoState.SPECIMEN_SCORE;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Red);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Red);
        follower = new Follower(hardwareMap);
        autoSelector = new SelectLinear(this);

        cycling = autoSelector.selectSkipCycle();
        basketDeposit = autoSelector.selectScoring();

        robot.setBulkReadManual();

        updater = new AutoUpdater(robot, follower, true, true, basketDeposit);

        telemetry.addData("Cycling",cycling);
        telemetry.addData("BasketDeposit",basketDeposit);
        telemetry.update();

        waitForStart();

        overallTimer.reset();

        while (opModeIsActive() && !isStopRequested()) {
            updater.update(state);
            robot.clearBulkCache();

            switch (state) {
                case SPECIMEN_SCORE:
                    updater.specimenScoreRed(true, false);
                    state = AutoUpdater.AutoState.SUBMERSIBLE_CYCLE_DEPO;
                    break;
                case SUBMERSIBLE_CYCLE_DEPO:
                    updater.submersibleDepoRed();
                    break;
                case FIRST_SAMPLE_INTAKE:
                    updater.intakeFirstSampleRed();
                    break;
                case FIRST_SAMPLE_DEPO:
                    updater.depoFirstSampleRed();
                    break;
                case SECOND_SAMPLE_INTAKE:
                    updater.intakeSecondSampleRed();
                    break;
                case SECOND_SAMPLE_DEPO:
                    updater.depoSecondSampleRed();
                    break;
                case THIRD_SAMPLE_INTAKE:
                    updater.intakeThirdSampleRed();
                    break;
                case THIRD_SAMPLE_DEPO:
                    updater.depoThirdSampleRed();
                    break;
            }
        }
    }
}