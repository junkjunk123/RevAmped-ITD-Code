package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition;

import com.pedropathing.localization.GoBildaPinpointDriver;
import com.pedropathing.localization.Pose;
import com.pedropathing.pathgen.MathFunctions;
import com.pedropathing.pathgen.Vector;
import com.pedropathing.util.NanoTimer;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.util.Objects;

import revAmped.components.Hardware.HwDevice;
import revAmped.purepursuit.util.Range;

public class PinpointGyro implements HwDevice {
    private String id;
    private Pose startPose;
    private Pose currentPose;
    private Pose driveVelocity;
    private final GoBildaPinpointDriver pinpoint;
    private NanoTimer timer = new NanoTimer();
    private double deltaTime = 0;

    public PinpointGyro(HardwareMap hardwareMap, String id, Pose startPose, RobotRevampedITD.AllianceColor alliance) {
        this.id = id;
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        pinpoint.setOffsets(-78, 2.5);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        this.startPose = startPose;
        this.currentPose = startPose;
        timer.resetTimer();
    }

    @Override
    public String getId() {
        return id;
    }

    @Override
    public void update() {
        if (startPose != currentPose) {
            deltaTime = timer.getElapsedTimeSeconds();
        }
        timer.resetTimer();
        pinpoint.update(GoBildaPinpointDriver.readData.ONLY_UPDATE_HEADING);
        Pose previousPose = currentPose;
        currentPose = getPoseEstimate(pinpoint.getPosition(), currentPose, deltaTime);
        driveVelocity = MathFunctions.subtractPoses(currentPose, previousPose);
        driveVelocity.scalarDivide(deltaTime);
    }

    public void setPose(Pose set) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, set.getX(), set.getY(), AngleUnit.RADIANS, set.getHeading()));
        currentPose = set;
    }

    public void resetHeading(double heading) {
        setPose(new Pose(currentPose.getX(), currentPose.getY(), heading));
    }

    public void resetHeading() {
        resetHeading(0);
    }

    public double getHeading() {
        return currentPose.getHeading();
    }

    public Pose getPose() {
        return currentPose.copy();
    }

    public Pose getStartPose() {
        return startPose;
    }

    public void setStartPose(Pose setStart) {
        if (!Objects.equals(startPose, new Pose()) && startPose != null) {
            Pose currentPose = MathFunctions.subtractPoses(MathFunctions.rotatePose(this.currentPose, -startPose.getHeading(), false), startPose);
            setPose(MathFunctions.addPoses(setStart, MathFunctions.rotatePose(currentPose, setStart.getHeading(), false)));
        } else {
            setPose(setStart);
        }

        this.startPose = setStart;
    }

    private Pose getPoseEstimate(Pose2D pinpointEstimate, Pose currentPose, double deltaTime) {
        if (Double.isNaN(pinpointEstimate.getX(DistanceUnit.INCH)) || Double.isNaN(pinpointEstimate.getY(DistanceUnit.INCH)) || Double.isNaN(pinpointEstimate.getHeading(AngleUnit.RADIANS))) {
            return MathFunctions.addPoses(currentPose, new Pose(driveVelocity.getX() * deltaTime, driveVelocity.getY() * deltaTime, driveVelocity.getHeading() * deltaTime));
        }

        Pose estimate = new Pose(pinpointEstimate.getX(DistanceUnit.INCH), pinpointEstimate.getY(DistanceUnit.INCH), pinpointEstimate.getHeading(AngleUnit.RADIANS));

        if (estimate.roughlyEquals(new Pose(), 0.002)) {
            return MathFunctions.addPoses(currentPose, new Pose(driveVelocity.getX() * deltaTime, driveVelocity.getY() * deltaTime, driveVelocity.getHeading() * deltaTime));
        }

        return estimate;
    }
}
