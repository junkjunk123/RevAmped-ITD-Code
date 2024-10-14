package revAmped.components.ITDMechanisms;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcontroller.external.samples.SensorSparkFunOTOS;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RevAmped2022.Autonomous.IntoTheDeep.Utils.ITDCoordinates;
import org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import java.util.List;
import java.util.Objects;

import revAmped.components.ITDMechanisms.Webcam.ITDWebcam;

public class RobotRevampedITD {
    protected Telemetry telemetry;

    public List<LynxModule> allHubs;

    public final ITDWebcam webcam;

    public final AnalogInput leftDistanceSensor;
    public final AnalogInput rightDistanceSensor;

    public SampleMecanumDrive drive;

    public final ITDPinPointSensor pinpoint;

    public enum AllianceColor {
        None,
        Blue,
        Red;
    }

    private AllianceColor allianceColor;

    public RobotRevampedITD(OpMode op) {
        this(op, AllianceColor.None);
    }

    public RobotRevampedITD(OpMode op, AllianceColor allianceColor) {
        this.allianceColor = allianceColor;
        int numberMissing = 0;
        HardwareMap hardwareMap = op.hardwareMap;
        this.telemetry = op.telemetry;

        hardwareMap.logDevices();

        allHubs = hardwareMap.getAll(LynxModule.class);

        drive = new SampleMecanumDrive(hardwareMap);

        ITDWebcam webcam = null;
        try {
            webcam = hardwareMap.get(ITDWebcam.class,"webcam");
        } catch (Exception e) {
            RobotLog.e("missing: webcam" + e.getMessage());
            telemetry.addLine("missing: webcam");
            numberMissing++;
        }
        this.webcam = webcam;

        GoBildaPinpointDriver pinpoint = null;
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class,"pinpoint");
        } catch (Exception e) {
            RobotLog.e("missing: pinpoint" + e.getMessage());
            telemetry.addLine("missing: pinpoint");
            numberMissing++;
        }
        this.pinpoint = new ITDPinPointSensor("pinpoint",pinpoint);

        leftDistanceSensor = null;
        rightDistanceSensor = null;
    }

    /**
     * set the bulk read mode.  Default to OFF
     * @param mode bulk read mode
     */
    public void setBulkReadMode(LynxModule.BulkCachingMode mode) {
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(mode);
        }
    }

    /**
     * set the bulk read mode to manual.  You must call #clearBulkCache() at the
     * beginning of the loop
     * @see #clearBulkCache()
     */
    public void setBulkReadManual() {
        setBulkReadMode(LynxModule.BulkCachingMode.MANUAL);
    }

    /**
     * Will run one bulk read per cycle,
     * even as frontLeftMotor.getPosition() is called twice
     * because the caches are being handled manually and cleared
     * once a loop
     */
    public void clearBulkCache() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }

    public void close() {
        webcam.close();
        RobotLog.vv("Close", "Stopped");
    }

    public void prepareForTeleOp() {
        retract();
        close();
    }

    public void prepareForTeleOp(Pose endPose) {
        AllianceColorInstance.setStartPose(endPose);
        prepareForTeleOp();
    }

    public void retract() {}

    public AllianceColor getAllianceColor() {
        return allianceColor;
    }

    public boolean isRed() {
        if (allianceColor == AllianceColor.Red) {
            return true;
        }

        return false;
    }

    public boolean isBlue() {
        if (allianceColor == AllianceColor.Blue) {
            return true;
        }

        return false;
    }

    public void setAllianceColor(AllianceColor allianceColor) {
        this.allianceColor = allianceColor;

        if (allianceColor == AllianceColor.Blue) {
            pinpoint.getPoseUpdater().setStartingPose(ITDCoordinates.BLUE_BASKET_SIDE_START_POSITION);
        } else if (allianceColor == AllianceColor.Red) {
            pinpoint.getPoseUpdater().setStartingPose(ITDCoordinates.RED_BASKET_SIDE_START_POSITION);
        } else {
            pinpoint.getPoseUpdater().setStartingPose(new Pose());
        }
    }

    public void teleopInit() {
        //Remember: No visible movement allowed here
        if (!Objects.equals(AllianceColorInstance.getStartPose(), new Pose())) {
            pinpoint.getPoseUpdater().setStartingPose(AllianceColorInstance.getStartPose());
        }
        pinpoint.start();
    }

    public void update() {
        clearBulkCache();
        pinpoint.update();
    }
}
