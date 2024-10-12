package org.firstinspires.ftc.teamcode.pedroPathing.localization.localizers;


import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Localizer;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.MathFunctions;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Vector;

/**
 * This is the Pinpoint class. This class extends the Localizer superclass and is a
 * localizer that uses the two wheel odometry set up with the IMU to have more accurate heading
 * readings. The diagram below, which is modified from Road Runner, shows a typical set up.
 *
 * The view is from the top of the robot looking downwards.
 *
 * left on robot is the y positive direction
 *
 * forward on robot is the x positive direction
 *
 *    /--------------\
 *    |     ____     |
 *    |     ----     |
 *    | ||        || |
 *    | ||        || |  ----> left (y positive)
 *    |              |
 *    |              |
 *    \--------------/
 *           |
 *           |
 *           V
 *    forward (x positive)
 * With the pinpoint your readings will be used in mm
 * to use inches ensure to divide your mm value by 25.4
 * @author Logan Nash
 * @version 1.0, 10/2/2024
 */
public class PinpointLocalizer extends Localizer {
    private HardwareMap hardwareMap;
    private Pose startPose;
    private GoBildaPinpointDriver odo;
    private double previousHeading;
    private double totalHeading;

    public PinpointLocalizer(HardwareMap map){ this(map, new Pose());}

    public PinpointLocalizer(HardwareMap map, Pose setStartPose){
        hardwareMap = map;

        odo = hardwareMap.get(GoBildaPinpointDriver.class,"pinpoint");

        //This uses mm, to use inches divide these numbers by 25.4
        odo.setOffsets(-84.0, -168.0); //these are tuned for 3110-0002-0001 Product Insight #1
        //TODO: Tune urself if needed
        odo.setYawScalar(1.0);

        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        //odo.setEncoderResolution(13.26291192);

        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);

        odo.resetPosAndIMU();

        setStartPose(setStartPose);
        totalHeading = 0;
        previousHeading = startPose.getHeading();

        resetPinpoint();
    }
    @Override
    public Pose getPose() {
        Pose2D pose = odo.getPosition();
        return new Pose(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.RADIANS));
    }

    @Override
    public Pose getVelocity() {
        Pose2D pose = odo.getVelocity();
        return new Pose(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.RADIANS));
    }

    @Override
    public Vector getVelocityVector() {
        Pose2D pose = odo.getVelocity();
        Vector returnVector = new Vector();
        returnVector.setOrthogonalComponents(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH));
        return returnVector;
    }

    @Override
    public void setStartPose(Pose setStart) {startPose = setStart;}

    @Override
    public void setPose(Pose setPose) {
        resetPinpoint();
        Pose setPinpointPose = MathFunctions.subtractPoses(setPose, startPose);
        odo.setPosition(new Pose2D(DistanceUnit.INCH, setPinpointPose.getX(), setPinpointPose.getY(), AngleUnit.RADIANS, setPinpointPose.getHeading()));
    }

    @Override
    public void update() {
        odo.update();
        totalHeading += MathFunctions.getSmallestAngleDifference(odo.getHeading(),previousHeading);
        previousHeading = odo.getHeading();
    }

    @Override
    public double getTotalHeading() {
        return totalHeading;
    }

    @Override
    public double getForwardMultiplier() {
        return odo.getEncoderX();
    }

    @Override
    public double getLateralMultiplier() {
        return odo.getEncoderY();
    }

    @Override
    public double getTurningMultiplier() {
        return odo.getYawScalar();
    }

    @Override
    public void resetIMU() {
        odo.recalibrateIMU();
    }

    public void resetPinpoint(){
        odo.resetPosAndIMU();
    }
}
