package revAmped.components.ITDMechanisms;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.PoseUpdater;

import revAmped.components.Hardware.HwDevice;

public class ITDPinPointSensor extends HwDevice {
    private final GoBildaPinpointDriver pinpoint;

    private final PoseUpdater poseUpdater;

    private boolean running = false;

    protected ITDPinPointSensor(String id, GoBildaPinpointDriver pinpoint, Pose startPose) {
        super(id);
        this.pinpoint = pinpoint;
        poseUpdater = new PoseUpdater(hardwareMap);
        poseUpdater.setStartingPose(startPose);
    }

    public void update() {
        if (running) {
            poseUpdater.update();
        }
    }

    public GoBildaPinpointDriver getSensor() {
        return pinpoint;
    }

    public PoseUpdater getPoseUpdater() {
        return poseUpdater;
    }

    public Pose getPose() {
        return poseUpdater.getPose();
    }

    public boolean isRunning() {
        return running;
    }

    public void start() {
        running = true;
    }

    public void pause() {
        running = false;
    }
}
