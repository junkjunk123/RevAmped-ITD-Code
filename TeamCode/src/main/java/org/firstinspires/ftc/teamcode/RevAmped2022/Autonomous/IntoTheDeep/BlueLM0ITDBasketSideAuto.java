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
@Autonomous(name = "BlueLM0ITDBasketSideAuto",group = "Game")
public class BlueLM0ITDBasketSideAuto extends LinearOpMode {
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
        robot = new RobotRevampedITD(this, RobotRevampedITD.AllianceColor.Blue);
        AllianceColorInstance.setAllianceColor(RobotRevampedITD.AllianceColor.Blue);
        follower = new Follower(hardwareMap);
        autoSelector = new SelectLinear(this);

        cycling = autoSelector.selectSkipCycle();
        basketDeposit = autoSelector.selectScoring();

        robot.setBulkReadManual();

        updater = new AutoUpdater(robot, follower, false, true, basketDeposit);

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
                    updater.specimenScoreBlue(true, false);
                    state = AutoUpdater.AutoState.SUBMERSIBLE_CYCLE_DEPO;
                    break;
                case SUBMERSIBLE_CYCLE_DEPO:
                    updater.submersibleDepoBlue();
                    break;
                case FIRST_SAMPLE_INTAKE:
                    updater.intakeFirstSampleBlue();
                    break;
                case FIRST_SAMPLE_DEPO:
                    updater.depoFirstSampleBlue();
                    break;
                case SECOND_SAMPLE_INTAKE:
                    updater.intakeSecondSampleBlue();
                    break;
                case SECOND_SAMPLE_DEPO:
                    updater.depoSecondSampleBlue();
                    break;
                case THIRD_SAMPLE_INTAKE:
                    updater.intakeThirdSampleBlue();
                    break;
                case THIRD_SAMPLE_DEPO:
                    updater.depoThirdSampleBlue();
                    break;
            }
        }
    }
}