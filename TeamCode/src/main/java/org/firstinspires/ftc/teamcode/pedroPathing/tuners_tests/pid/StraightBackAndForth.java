package org.firstinspires.ftc.teamcode.pedroPathing.tuners_tests.pid;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.BezierLine;
import com.pedropathing.pathgen.BezierPoint;
import com.pedropathing.pathgen.Path;
import com.pedropathing.pathgen.Point;
import com.pedropathing.util.CustomPIDFCoefficients;
import com.pedropathing.util.NanoTimer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.FConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.constants.LConstants;

/**
 * This is the StraightBackAndForth autonomous OpMode. It runs the robot in a specified distance
 * straight forward. On reaching the end of the forward Path, the robot runs the backward Path the
 * same distance back to the start. Rinse and repeat! This is good for testing a variety of Vectors,
 * like the drive Vector, the translational Vector, and the heading Vector. Remember to test your
 * tunings on CurvedBackAndForth as well, since tunings that work well for straight lines might
 * have issues going in curves.
 *
 * @author Anyi Lin - 10158 Scott's Bots
 * @author Aaron Yang - 10158 Scott's Bots
 * @author Harrison Womack - 10158 Scott's Bots
 * @version 1.0, 3/12/2024
 */

@Config
@Autonomous (name = "Straight Back And Forth", group = "PIDF Tuning")
public class StraightBackAndForth extends OpMode {
    private Telemetry telemetryA;

    public static double DISTANCE = 2;

    private boolean forward = true;

    private Follower follower;

    private Path forwards;
    private Path backwards;

    public static double P;
    public static double D;
    public static double I;
    public static double F;

    private NanoTimer timer;

    /**
     * This initializes the Follower and creates the forward and backward Paths. Additionally, this
     * initializes the FTC Dashboard telemetry.
     */
    @Override
    public void init() {
        follower = new Follower(hardwareMap, FConstants.class, LConstants.class);
        forwards = new Path(new BezierPoint(new Point(0,DISTANCE)));
        forwards.setConstantHeadingInterpolation(0);
        //backwards = new Path(new BezierPoint(new Point(0,0)));
        //backwards.setConstantHeadingInterpolation(0);

        follower.followPath(forwards);

        telemetryA = new MultipleTelemetry(this.telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetryA.addLine("This will init the robot in a straight line going " + DISTANCE
                            + " inches forward. The robot will go forward and backward continuously"
                            + " along the path. Make sure you have enough room.");
        follower.poseUpdater.getLocalizer().setStartPose(new Pose(0, 0, 0));
        telemetryA.update();

        timer = new NanoTimer();

        Follower.useCentripetal = false;
        Follower.useDrive = false;
        Follower.useHeading = false;
        follower.setMaxPower(0);
    }

    @Override
    public void start() {
        follower.setTranslationalSwitch(15);
    }

    /**
     * This runs the OpMode, updating the Follower as well as printing out the debug statements to
     * the Telemetry, as well as the FTC Dashboard.
     */
    @Override
    public void loop() {
        follower.setSecondaryTranslationalPIDF(new CustomPIDFCoefficients(P, 0, D, 0));
        follower.setTranslationalPIDF(new CustomPIDFCoefficients(P, 0, D, 0));
        telemetryA.addData("translationalP", FollowerConstants.translationalPIDFCoefficients.P);

        follower.update();

        double time = timer.getElapsedTimeSeconds();
        timer.resetTimer();

        /*
        if (follower.getTranslationalError().getMagnitude() < 1/2) {
            Follower.useTranslational = false;
        } else {
            Follower.useTranslational = true;
        }

        if (MathFunctions.getTurnDirection(follower.getPose().getHeading(), 0) * MathFunctions.getSmallestAngleDifference(follower.getPose().getHeading(), 0) < FollowerConstants.headingPIDFSwitch/3) {
            Follower.useHeading = false;
        } else {
            Follower.useHeading = true;
        }

         */

        telemetryA.addData("going forward", forward);
        telemetryA.addData("time",time);
        telemetryA.update();
        //follower.telemetryDebug(telemetryA);
    }
}
