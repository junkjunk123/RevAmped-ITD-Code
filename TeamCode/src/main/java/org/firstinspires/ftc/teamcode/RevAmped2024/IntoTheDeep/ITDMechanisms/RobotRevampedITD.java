package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.ClawDistanceSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.PinpointGyro;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.TrapdoorServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import java.util.ArrayList;
import java.util.List;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.Hardware.HwUltrasonicSensor;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.ITDWebcam;

public class RobotRevampedITD {
    protected Telemetry telemetry;

    public List<LynxModule> allHubs;

    //public final ITDWebcam webcam;

    public final HwServo intakeFlipper;
    public final TrapdoorServo intakeTrapdoor;
    public final HwServo hslideLock;

    public final HwMotor intake;
    public final hSlideMotor hslides;
    public final vSlideMotor vslides;

    public final HwSwitch hSwitch;
    public final HwSwitch vSwitch;

    public final VHSlides VHSlide;

    public final HwServo depoArm; //Primary arm motion - changes between basket and specimen position
    public final HwServo depoTilt; //Up and down motion
    public final HwServo depoWrist; //Side to side motion
    public final HwServo depoClaw;

    public final ClawDistanceSensor clawDistanceSensor;

    public final PinpointGyro pinpoint;

    public final ITDColorSensor colorSensor;

    public final HwUltrasonicSensor leftDistanceSensor;
    public final HwUltrasonicSensor rightDistanceSensor;

    public SampleMecanumDrive drive;

    public enum AllianceColor {
        None,
        Blue,
        Red;
    }

    private AllianceColor allianceColor;

    public List<HwServo> servos = new ArrayList<>();

    public RobotRevampedITD(OpMode op) {
        this(op, AllianceColor.None, new Pose());
    }

    public RobotRevampedITD(OpMode op, AllianceColor allianceColor) {
        this(op, allianceColor, new Pose());
    }

    public RobotRevampedITD(OpMode op, AllianceColor allianceColor, Pose startPose) {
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

        TrapdoorServo intakeTrapdoor = null;
        try {
            intakeTrapdoor = new TrapdoorServo(hardwareMap, "intakeTrapdoor",ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        } catch (Exception e) {
            RobotLog.e("missing: intakeTrapdoor" + e.getMessage());
            telemetry.addLine("missing: intakeTrapdoor");
            numberMissing++;
        }
        this.intakeTrapdoor = intakeTrapdoor;
        servos.add(this.intakeTrapdoor);

        HwServo hslideLock = null;
        try {
            hslideLock = new HwServo(hardwareMap, "intakeLock", ITDConstants.HSLIDE_LOCK_DOWN);
        } catch (Exception e) {
            RobotLog.e("missing: intakeLock" + e.getMessage());
            telemetry.addLine("missing: intakeLock");
            numberMissing++;
        }
        this.hslideLock = hslideLock;
        servos.add(this.hslideLock);

        HwServo depoClaw = null;
        try {
            depoClaw = new HwServo(hardwareMap, "depoClaw",ITDConstants.DEPO_CLAW_OPEN);
        } catch (Exception e) {
            RobotLog.e("missing: depoClaw" + e.getMessage());
            telemetry.addLine("missing: depoClaw");
            numberMissing++;
        }
        this.depoClaw = depoClaw;
        servos.add(this.depoClaw);

        HwServo depoArm = null;
        try {
            depoArm = new HwServo(hardwareMap, "depoArm",ITDConstants.DEPO_ARM_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: depoArm" + e.getMessage());
            telemetry.addLine("missing: depoArm");
            numberMissing++;
        }
        this.depoArm = depoArm;
        servos.add(this.depoArm);

        HwServo depoTilt = null;
        try {
            depoTilt = new HwServo(hardwareMap, "depoTilt", ITDConstants.DEPO_TILT_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: depoTilt" + e.getMessage());
            telemetry.addLine("missing : depoArm");
            numberMissing++;
        }
        this.depoTilt = depoTilt;
        servos.add(this.depoTilt);

        HwServo depoWrist = null;
        try{
            depoWrist = new HwServo(hardwareMap, "depoWrist", ITDConstants.DEPO_WRIST_TRANSFER);
        } catch(Exception e){
            RobotLog.e("missing: depoWrist" + e.getMessage());
            telemetry.addLine("missing : depoWrist");
            numberMissing++;
        }
        this.depoWrist = depoWrist;
        servos.add(this.depoWrist);

        HwServo VH_Slide = null;
        try {
            VH_Slide = new HwServo(hardwareMap, "VHSlide", ITDConstants.VH_SLIDE_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: VHSlide" + e.getMessage());
            telemetry.addLine("missing : VHSlide");
            numberMissing++;
        }

        HwServo VH_MGN = null;
        try {
            VH_MGN = new HwServo(hardwareMap, "VH_MGN", ITDConstants.VH_MGN_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: VH_MGN" + e.getMessage());
            telemetry.addLine("missing : VH_MGN");
            numberMissing++;
        }

        VHSlide = new VHSlides(VH_MGN, VH_Slide);

        servos.add(VH_Slide);
        servos.add(VH_MGN);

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

        HwSwitch vSwitch = null;
        try {
            vSwitch = new HwSwitch(hardwareMap, "vswitch",true, false);
        } catch (Exception e) {
            RobotLog.e("missing: vSwitch" + e.getMessage());
            telemetry.addLine("missing: vSwitch");
            numberMissing++;
        }
        this.vSwitch = vSwitch;

        HwSwitch hSwitch = null;
        try {
            hSwitch = new HwSwitch(hardwareMap,
                    "hSwitch", true, true);
        } catch (Exception e) {
            RobotLog.e("missing: hSwitch" + e.getMessage());
            telemetry.addLine("missing: hswitch");
            numberMissing++;
        }
        this.hSwitch = hSwitch;

        ClawDistanceSensor clawDistanceSensor = null;
        try {
            clawDistanceSensor = new ClawDistanceSensor(hardwareMap,"clawDistance");
        } catch (Exception e) {
            RobotLog.e("missing: clawDistance" + e.getMessage());
            telemetry.addLine("missing: clawDistance");
            numberMissing++;
        }
        this.clawDistanceSensor = clawDistanceSensor;

        PinpointGyro pinpoint = null;
        try {
            pinpoint = new PinpointGyro(hardwareMap, "pinpoint", startPose, allianceColor);
        } catch (Exception e) {
            RobotLog.e("missing: pinpoint" + e.getMessage());
            telemetry.addLine("missing: pinpoint");
            numberMissing++;
        }
        this.pinpoint = pinpoint;

        hSlideMotor hslides = null;
        try {
            hslides = new hSlideMotor(hardwareMap, "hslides", DcMotorSimple.Direction.REVERSE, this.hSwitch, this.hslideLock);
        } catch (Exception e) {
            RobotLog.e("missing: hslides" + e.getMessage());
            telemetry.addLine("missing: hslides");
            numberMissing++;
        }
        this.hslides = hslides;

        HwSlide bottomMotor = null;
        try {
            bottomMotor = new HwSlide(hardwareMap, "vslideMotorBottom", DcMotorSimple.Direction.REVERSE, vSwitch);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorBottom" + e.getMessage());
            telemetry.addLine("missing: vslideMotorBottom");
            numberMissing++;
        }

        HwSlide topMotor = null;
        try {
            topMotor = new HwSlide(hardwareMap, "vslideMotorTop", DcMotorSimple.Direction.FORWARD, vSwitch);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorTop" + e.getMessage());
            telemetry.addLine("missing: vslideMotorTop");
            numberMissing++;
        }

        vslides = new vSlideMotor(bottomMotor, topMotor);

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
        pinpoint.setAlliance(allianceColor);
    }

    public void teleopInit() {}

    public void update() {
        for (HwServo servo : servos) {
            servo.update();
        }

        colorSensor.update();
        intake.update();
        hslides.update();
        hSwitch.update();
        vSwitch.update();
        vslides.update();
        hslides.update();
        clawDistanceSensor.update();

        clearBulkCache();
    }

    public void update(boolean usePinpoint) {
        update();

        if (usePinpoint) {
            pinpoint.update();
        }
    }

    public static String allianceColorToString(AllianceColor allianceColor) {
        if (allianceColor == AllianceColor.Red) {
            return "red";
        } else if (allianceColor == AllianceColor.Blue) {
            return "blue";
        }

        return "none";
    }

    public String allianceColorToString() {
        return allianceColorToString(allianceColor);
    }
}
