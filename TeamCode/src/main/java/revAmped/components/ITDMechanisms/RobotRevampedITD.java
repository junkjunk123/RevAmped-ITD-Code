package revAmped.components.ITDMechanisms;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import java.util.ArrayList;
import java.util.List;

import revAmped.components.Hardware.DoorServo;
import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.ITDMechanisms.Intake.ITDColorSensor;
import revAmped.components.ITDMechanisms.Webcam.ITDWebcam;

public class RobotRevampedITD {
    protected Telemetry telemetry;

    public List<LynxModule> allHubs;

    //public final ITDWebcam webcam;

    public final HwServo intakeFlipper;
    public final DoorServo intakeTrapdoor;
    public final HwServo hslideLock;

    public final HwMotor intake;
    public final HwMotor hslides;

    public final HwSwitch hSwitch;

    public final ITDColorSensor colorSensor;

    public final AnalogInput leftDistanceSensor;
    public final AnalogInput rightDistanceSensor;

    public SampleMecanumDrive drive;

    public enum AllianceColor {
        None,
        Blue,
        Red;
    }

    private AllianceColor allianceColor;

    public List<HwServo> servos = new ArrayList<>();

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
        /*
        try {
            webcam = hardwareMap.get(ITDWebcam.class,"webcam");
        } catch (Exception e) {
            RobotLog.e("missing: webcam" + e.getMessage());
            telemetry.addLine("missing: webcam");
            numberMissing++;
        }
        this.webcam = webcam;
         */

        HwServo intakeFlipper = null;
        try {
            intakeFlipper = new HwServo(hardwareMap, "intakeFlipper", ITDConstants.INTAKE_FLIPPER_UP);
        } catch (Exception e) {
            RobotLog.e("missing: twobar" + e.getMessage());
            telemetry.addLine("missing: twobar");
            numberMissing++;
        }
        this.intakeFlipper = intakeFlipper;
        servos.add(this.intakeFlipper);

        DoorServo intakeTrapdoor = null;
        try {
            intakeTrapdoor = new DoorServo(hardwareMap, "intakeTrapdoor",ITDConstants.INTAKE_TRAPDOOR_CLOSED,ITDConstants.INTAKE_TRAPDOOR_OPEN,ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        } catch (Exception e) {
            RobotLog.e("missing: intakeTrapdoor" + e.getMessage());
            telemetry.addLine("missing: intakeTrapdoor");
            numberMissing++;
        }
        this.intakeTrapdoor = intakeTrapdoor;
        servos.add(this.intakeTrapdoor);

        HwServo hslideLock = null;
        try {
            hslideLock = new HwServo(hardwareMap, "intakeLock", ITDConstants.HSLIDE_LOCK_UP);
        } catch (Exception e) {
            RobotLog.e("missing: intakeLock" + e.getMessage());
            telemetry.addLine("missing: intakeLock");
            numberMissing++;
        }
        this.hslideLock = hslideLock;
        servos.add(this.hslideLock);

        HwMotor intake = null;
        try {
            intake = new HwMotor(hardwareMap, "intake", DcMotorSimple.Direction.FORWARD);
        } catch (Exception e) {
            RobotLog.e("missing: intake" + e.getMessage());
            telemetry.addLine("missing: intake");
            numberMissing++;
        }
        this.intake = intake;

        ITDColorSensor colorSensor = null;
        try {
            colorSensor = new ITDColorSensor(hardwareMap, "colorSensor",false);
        } catch (Exception e) {
            RobotLog.e("missing: colorSensor" + e.getMessage());
            telemetry.addLine("missing: colorSensor");
            numberMissing++;
        }
        this.colorSensor = colorSensor;

        HwMotor hslides = null;
        try {
            hslides = new HwMotor(hardwareMap, "hslides", DcMotorSimple.Direction.REVERSE);
        } catch (Exception e) {
            RobotLog.e("missing: hslides" + e.getMessage());
            telemetry.addLine("missing: hslides");
            numberMissing++;
        }
        this.hslides = hslides;

        HwSwitch hSwitch = null;
        try {
            hSwitch = new HwSwitch(hardwareMap,
                    "hSwitch", true, true, false);
        } catch (Exception e) {
            RobotLog.e("missing: hSwitch" + e.getMessage());
            numberMissing++;
        }
        this.hSwitch = hSwitch;

        leftDistanceSensor = null;
        rightDistanceSensor = null;

        if (numberMissing > 0) {
            telemetry.addData("Missing Devices", numberMissing);
        }
        telemetry.update();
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
    }

    public void teleopInit() {
        //Remember: No visible movement allowed here
    }

    public void update() {
        for (HwServo servo : servos) {
            servo.update();
        }

        colorSensor.update();
        intake.update();
        hslides.update();
        hSwitch.update();

        clearBulkCache();
    }
}
