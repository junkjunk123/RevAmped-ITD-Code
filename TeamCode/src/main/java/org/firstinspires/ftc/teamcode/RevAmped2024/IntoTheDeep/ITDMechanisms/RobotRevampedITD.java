package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms;

import android.graphics.Path;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.BlueSampleAuto;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Autonomous.RedSampleAuto;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.ClawDistanceSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.PinpointGyro;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFlipperServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.TrapdoorServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.TeleOp.ITDTeleOp;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import java.net.InetAddress;
import java.util.ArrayList;
import java.util.List;

import revAmped.components.Hardware.HwMecanumDrive;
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

    public IntakeFlipperServo intakeFlipper;
    public TrapdoorServo intakeTrapdoor;
    public HwServo hslideLock;

    public final HwMotor intake;
    public final hSlideMotor hslides;
    public final vSlideMotor vslides;

    public final HwSwitch hSwitch;
    public final HwSwitch vSwitch;

    public VHSlides VHSlide;

    public DepoArmServo depoArm; //Primary arm motion - changes between basket and specimen position
    public DepoTiltServo depoTilt; //Up and down motion
    public DepoWristServo depoWrist; //Side to side motion
    public DepoClawServo depoClaw;

    public final ClawDistanceSensor clawDistanceSensor;

    public final PinpointGyro pinpoint;

    public final ITDColorSensor colorSensor;

    public final HwUltrasonicSensor leftDistanceSensor;
    public final HwUltrasonicSensor rightDistanceSensor;

    public final ITDWebcam limelight;

    public SampleMecanumDrive drive;

    public enum AllianceColor {
        None,
        Blue,
        Red;
    }

    private AllianceColor allianceColor;

    private boolean specimen = false;

    public List<HwServo> servos = new ArrayList<>();

    public enum CycleState {
        NEUTRAL,
        SAMPLE_INTAKE,
        TRANSFER,
        LOW_BASKET_DEPO,
        HIGH_BASKET_DEPO,
        GIVE_TO_HUMAN_PLAYER,
        SPECIMEN_INTAKE,
        SPECIMEN_DEPO,
    }
    private CycleState cycleState;
    private boolean allianceSpecificIntakeOnly = false;

    public RobotRevampedITD(OpMode op) {
        this(op, AllianceColor.None, new Pose());
    }

    public RobotRevampedITD(OpMode op, AllianceColor allianceColor) {
        this(op, allianceColor, new Pose());
    }

    public RobotRevampedITD(OpMode op, AllianceColor allianceColor, boolean startWithSample) {
        this.allianceColor = allianceColor;
        int numberMissing = 0;
        HardwareMap hardwareMap = op.hardwareMap;
        this.telemetry = op.telemetry;

        hardwareMap.logDevices();

        allHubs = hardwareMap.getAll(LynxModule.class);

        drive = new SampleMecanumDrive(hardwareMap);

        ITDWebcam limelight = null;
        try {
            limelight = new ITDWebcam(hardwareMap, "webcam");
        } catch (Exception e) {
            RobotLog.e("missing: webcam" + e.getMessage());
            telemetry.addLine("missing: webcam");
            numberMissing++;
        }
        this.limelight = limelight;

        pinpoint = null;

        IntakeFlipperServo intakeFlipper = null;
        try {
            intakeFlipper = new IntakeFlipperServo(hardwareMap, "intakeFlipper", ITDConstants.INTAKE_FLIPPER_UP);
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

        DepoClawServo depoClaw = null;
        try {
            depoClaw = new DepoClawServo(hardwareMap, "depoClaw",ITDConstants.DEPO_CLAW_LOOSE_CLOSED, DepoClawServo.ClawState.LOOSE_CLOSED);
        } catch (Exception e) {
            RobotLog.e("missing: depoClaw" + e.getMessage());
            telemetry.addLine("missing: depoClaw");
            numberMissing++;
        }
        this.depoClaw = depoClaw;
        servos.add(this.depoClaw);

        DepoArmServo depoArm = null;
        try {
            depoArm = new DepoArmServo(hardwareMap, "depoArm",ITDConstants.DEPO_ARM_NEUTRAL, DepoArmServo.ArmState.NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: depoArm" + e.getMessage());
            telemetry.addLine("missing: depoArm");
            numberMissing++;
        }
        this.depoArm = depoArm;
        servos.add(this.depoArm);

        DepoTiltServo depoTilt = null;
        try {
            depoTilt = new DepoTiltServo(hardwareMap, "depoTilt", ITDConstants.DEPO_TILT_NEUTRAL, DepoTiltServo.TiltState.NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: depoTilt" + e.getMessage());
            telemetry.addLine("missing : depoArm");
            numberMissing++;
        }
        this.depoTilt = depoTilt;
        servos.add(this.depoTilt);

        DepoWristServo depoWrist = null;
        try{
            depoWrist = new DepoWristServo(hardwareMap, "depoWrist", ITDConstants.DEPO_WRIST_TRANSFER, this.pinpoint);
        } catch(Exception e){
            RobotLog.e("missing: depoWrist" + e.getMessage());
            telemetry.addLine("missing : depoWrist");
            numberMissing++;
        }
        this.depoWrist = depoWrist;
        servos.add(this.depoWrist);

        HwServo VH_MGN_Left = null;
        try {
            VH_MGN_Left = new HwServo(hardwareMap, "VH_MGN_Left", ITDConstants.VH_MGN_LEFT_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: VHSlide" + e.getMessage());
            telemetry.addLine("missing : VHSlide");
            numberMissing++;
        }

        HwServo VH_MGN_Right = null;
        try {
            VH_MGN_Right = new HwServo(hardwareMap, "VH_MGN_Right", ITDConstants.VH_MGN_RIGHT_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: VH_MGN_RIGHT" + e.getMessage());
            telemetry.addLine("missing : VH_MGN_Right");
            numberMissing++;
        }

        VHSlide = new VHSlides(VH_MGN_Right, VH_MGN_Left, VHSlides.MGNState.NEUTRAL);

        servos.add(VH_MGN_Left);
        servos.add(VH_MGN_Right);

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

        vslides = new vSlideMotor(bottomMotor, topMotor, vSwitch);

        leftDistanceSensor = null;
        rightDistanceSensor = null;

        setBulkReadManual();

        if (numberMissing > 0) {
            telemetry.addData("Missing Devices", numberMissing);
        }
        telemetry.update();
    }

    //AUTO-Specimen Preload
    public RobotRevampedITD(OpMode opMode, AllianceColor allianceColor, Follower follower) {
        this.allianceColor = allianceColor;
        int numberMissing = 0;
        HardwareMap hardwareMap = opMode.hardwareMap;
        this.telemetry = opMode.telemetry;

        hardwareMap.logDevices();

        allHubs = hardwareMap.getAll(LynxModule.class);

        drive = new SampleMecanumDrive(hardwareMap);

        ITDWebcam limelight = null;
        try {
            limelight = new ITDWebcam(hardwareMap, "webcam");
        } catch (Exception e) {
            RobotLog.e("missing: webcam" + e.getMessage());
            telemetry.addLine("missing: webcam");
            numberMissing++;
        }
        this.limelight = limelight;

        pinpoint = null;

        IntakeFlipperServo intakeFlipper = null;
        try {
            intakeFlipper = new IntakeFlipperServo(hardwareMap, "intakeFlipper", ITDConstants.INTAKE_FLIPPER_UP);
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

        DepoClawServo depoClaw = null;
        try {
            depoClaw = new DepoClawServo(hardwareMap, "depoClaw",ITDConstants.DEPO_CLAW_CLOSED);
        } catch (Exception e) {
            RobotLog.e("missing: depoClaw" + e.getMessage());
            telemetry.addLine("missing: depoClaw");
            numberMissing++;
        }
        this.depoClaw = depoClaw;
        servos.add(this.depoClaw);

        DepoArmServo depoArm = null;
        try {
            depoArm = new DepoArmServo(hardwareMap, "depoArm",173/255f);
        } catch (Exception e) {
            RobotLog.e("missing: depoArm" + e.getMessage());
            telemetry.addLine("missing: depoArm");
            numberMissing++;
        }
        this.depoArm = depoArm;
        servos.add(this.depoArm);

        DepoTiltServo depoTilt = null;
        try {
            depoTilt = new DepoTiltServo(hardwareMap, "depoTilt", 122/255f);
        } catch (Exception e) {
            RobotLog.e("missing: depoTilt" + e.getMessage());
            telemetry.addLine("missing : depoArm");
            numberMissing++;
        }
        this.depoTilt = depoTilt;
        servos.add(this.depoTilt);

        DepoWristServo depoWrist = null;
        try{
            depoWrist = new DepoWristServo(hardwareMap, "depoWrist", ITDConstants.DEPO_WRIST_TRANSFER, this.pinpoint);
        } catch(Exception e){
            RobotLog.e("missing: depoWrist" + e.getMessage());
            telemetry.addLine("missing : depoWrist");
            numberMissing++;
        }
        this.depoWrist = depoWrist;
        servos.add(this.depoWrist);

        HwServo VH_MGN_Left = null;
        try {
            VH_MGN_Left = new HwServo(hardwareMap, "VH_MGN_Left", ITDConstants.VH_MGN_LEFT_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: VHSlide" + e.getMessage());
            telemetry.addLine("missing : VHSlide");
            numberMissing++;
        }

        HwServo VH_MGN_Right = null;
        try {
            VH_MGN_Right = new HwServo(hardwareMap, "VH_MGN_Right", ITDConstants.VH_MGN_RIGHT_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: VH_MGN_RIGHT" + e.getMessage());
            telemetry.addLine("missing : VH_MGN_Right");
            numberMissing++;
        }

        VHSlide = new VHSlides(VH_MGN_Right, VH_MGN_Left);

        servos.add(VH_MGN_Left);
        servos.add(VH_MGN_Right);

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

        vslides = new vSlideMotor(bottomMotor, topMotor, vSwitch);

        leftDistanceSensor = null;
        rightDistanceSensor = null;

        setBulkReadManual();

        if (numberMissing > 0) {
            telemetry.addData("Missing Devices", numberMissing);
        }
        telemetry.update();
    }

    public RobotRevampedITD(OpMode op, AllianceColor allianceColor, Pose startPose) {
        this.allianceColor = allianceColor;
        int numberMissing = 0;
        HardwareMap hardwareMap = op.hardwareMap;
        this.telemetry = op.telemetry;

        hardwareMap.logDevices();

        allHubs = hardwareMap.getAll(LynxModule.class);

        drive = new SampleMecanumDrive(hardwareMap);

        limelight = null;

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

        PinpointGyro pinpoint = null;
        try {
            pinpoint = new PinpointGyro(hardwareMap, "pinpoint", startPose, allianceColor);
        } catch (Exception e) {
            RobotLog.e("missing: pinpoint" + e.getMessage());
            telemetry.addLine("missing: pinpoint");
            numberMissing++;
        }
        this.pinpoint = pinpoint;

        IntakeFlipperServo intakeFlipper = null;
        try {
            intakeFlipper = new IntakeFlipperServo(hardwareMap, "intakeFlipper", ITDConstants.INTAKE_FLIPPER_UP);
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

        DepoClawServo depoClaw = null;
        try {
            depoClaw = new DepoClawServo(hardwareMap, "depoClaw",ITDConstants.DEPO_CLAW_OPEN);
        } catch (Exception e) {
            RobotLog.e("missing: depoClaw" + e.getMessage());
            telemetry.addLine("missing: depoClaw");
            numberMissing++;
        }
        this.depoClaw = depoClaw;
        servos.add(this.depoClaw);

        DepoArmServo depoArm = null;
        try {
            depoArm = new DepoArmServo(hardwareMap, "depoArm",ITDConstants.DEPO_ARM_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: depoArm" + e.getMessage());
            telemetry.addLine("missing: depoArm");
            numberMissing++;
        }
        this.depoArm = depoArm;
        servos.add(this.depoArm);

        DepoTiltServo depoTilt = null;
        try {
            depoTilt = new DepoTiltServo(hardwareMap, "depoTilt", ITDConstants.DEPO_TILT_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: depoTilt" + e.getMessage());
            telemetry.addLine("missing : depoArm");
            numberMissing++;
        }
        this.depoTilt = depoTilt;
        servos.add(this.depoTilt);

        DepoWristServo depoWrist = null;
        try{
            depoWrist = new DepoWristServo(hardwareMap, "depoWrist", ITDConstants.DEPO_WRIST_TRANSFER, this.pinpoint);
        } catch(Exception e){
            RobotLog.e("missing: depoWrist" + e.getMessage());
            telemetry.addLine("missing : depoWrist");
            numberMissing++;
        }
        this.depoWrist = depoWrist;
        servos.add(this.depoWrist);

        HwServo VH_MGN_Left = null;
        try {
            VH_MGN_Left = new HwServo(hardwareMap, "VH_MGN_Left", ITDConstants.VH_MGN_LEFT_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: VHSlide" + e.getMessage());
            telemetry.addLine("missing : VHSlide");
            numberMissing++;
        }

        HwServo VH_MGN_Right = null;
        try {
            VH_MGN_Right = new HwServo(hardwareMap, "VH_MGN_Right", ITDConstants.VH_MGN_RIGHT_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: VH_MGN_RIGHT" + e.getMessage());
            telemetry.addLine("missing : VH_MGN_Right");
            numberMissing++;
        }

        VHSlide = new VHSlides(VH_MGN_Right, VH_MGN_Left);

        servos.add(VH_MGN_Left);
        servos.add(VH_MGN_Right);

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

        vslides = new vSlideMotor(bottomMotor, topMotor, vSwitch);

        leftDistanceSensor = null;
        rightDistanceSensor = null;

        setBulkReadManual();

        if (numberMissing > 0) {
            telemetry.addData("Missing Devices", numberMissing);
        }
        telemetry.update();
    }

    public RobotRevampedITD(ITDTeleOp opMode, Pose startPose, AllianceColor allianceColor) {
        this.allianceColor = allianceColor;
        int numberMissing = 0;
        HardwareMap hardwareMap = opMode.hardwareMap;
        this.telemetry = opMode.telemetry;

        hardwareMap.logDevices();

        allHubs = hardwareMap.getAll(LynxModule.class);

        drive = new SampleMecanumDrive(hardwareMap);

        intakeFlipper = null;
        intakeTrapdoor = null;
        hslideLock = null;
        VHSlide = null;
        depoClaw = null;
        depoWrist = null;
        depoArm = null;
        depoTilt = null;
        leftDistanceSensor = null;
        rightDistanceSensor = null;
        limelight = null;
        clawDistanceSensor = null;

        PinpointGyro pinpoint = null;
        try {
            pinpoint = new PinpointGyro(hardwareMap, "pinpoint", startPose, allianceColor);
        } catch (Exception e) {
            RobotLog.e("missing: pinpoint" + e.getMessage());
            telemetry.addLine("missing: pinpoint");
            numberMissing++;
        }
        this.pinpoint = pinpoint;

        HwServo hslideLock = null;
        try {
            hslideLock = new HwServo(hardwareMap, "intakeLock", ITDConstants.HSLIDE_LOCK_DOWN);
        } catch (Exception e) {
            RobotLog.e("missing: intakeLock" + e.getMessage());
            telemetry.addLine("missing: intakeLock");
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

        vslides = new vSlideMotor(bottomMotor, topMotor, vSwitch);

        setBulkReadManual();

        if (numberMissing > 0) {
            telemetry.addData("Missing Devices", numberMissing);
        }
        telemetry.update();
    }

    public void initializeServos(ITDTeleOp op) {
        HardwareMap hardwareMap = op.hardwareMap;
        this.telemetry = op.telemetry;

        IntakeFlipperServo intakeFlipper = null;
        try {
            intakeFlipper = new IntakeFlipperServo(hardwareMap, "intakeFlipper", ITDConstants.INTAKE_FLIPPER_UP);
        } catch (Exception e) {
            RobotLog.e("missing: twobar" + e.getMessage());
            telemetry.addLine("missing: twobar");
        }
        this.intakeFlipper = intakeFlipper;
        servos.add(this.intakeFlipper);

        TrapdoorServo intakeTrapdoor = null;
        try {
            intakeTrapdoor = new TrapdoorServo(hardwareMap, "intakeTrapdoor",ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        } catch (Exception e) {
            RobotLog.e("missing: intakeTrapdoor" + e.getMessage());
            telemetry.addLine("missing: intakeTrapdoor");
        }
        this.intakeTrapdoor = intakeTrapdoor;
        servos.add(this.intakeTrapdoor);

        DepoClawServo depoClaw = null;
        try {
            depoClaw = new DepoClawServo(hardwareMap, "depoClaw",ITDConstants.DEPO_CLAW_OPEN);
        } catch (Exception e) {
            RobotLog.e("missing: depoClaw" + e.getMessage());
            telemetry.addLine("missing: depoClaw");
        }
        this.depoClaw = depoClaw;
        servos.add(this.depoClaw);

        DepoArmServo depoArm = null;
        try {
            depoArm = new DepoArmServo(hardwareMap, "depoArm",ITDConstants.DEPO_ARM_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: depoArm" + e.getMessage());
            telemetry.addLine("missing: depoArm");
        }
        this.depoArm = depoArm;
        servos.add(this.depoArm);

        DepoTiltServo depoTilt = null;
        try {
            depoTilt = new DepoTiltServo(hardwareMap, "depoTilt", ITDConstants.DEPO_TILT_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: depoTilt" + e.getMessage());
            telemetry.addLine("missing : depoArm");
        }
        this.depoTilt = depoTilt;
        servos.add(this.depoTilt);

        DepoWristServo depoWrist = null;
        try{
            depoWrist = new DepoWristServo(hardwareMap, "depoWrist", ITDConstants.DEPO_WRIST_TRANSFER, this.pinpoint);
        } catch(Exception e){
            RobotLog.e("missing: depoWrist" + e.getMessage());
            telemetry.addLine("missing : depoWrist");
        }
        this.depoWrist = depoWrist;
        servos.add(this.depoWrist);

        HwServo VH_MGN_Left = null;
        try {
            VH_MGN_Left = new HwServo(hardwareMap, "VH_MGN_Left", ITDConstants.VH_MGN_LEFT_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: VHSlide" + e.getMessage());
            telemetry.addLine("missing : VHSlide");
        }

        HwServo VH_MGN_Right = null;
        try {
            VH_MGN_Right = new HwServo(hardwareMap, "VH_MGN_Right", ITDConstants.VH_MGN_RIGHT_NEUTRAL);
        } catch (Exception e) {
            RobotLog.e("missing: VH_MGN_RIGHT" + e.getMessage());
            telemetry.addLine("missing : VH_MGN_Right");
        }

        VHSlide = new VHSlides(VH_MGN_Right, VH_MGN_Left);

        servos.add(VH_MGN_Left);
        servos.add(VH_MGN_Right);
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

    public void teleopInit() {
        hslides.hslideInit();
        vslides.vslideInit();
    }

    public void update() {
        hSwitch.update();
        vSwitch.update();
        colorSensor.update();
        //clawDistanceSensor.update();
        intake.update();
        hslides.update();
        vslides.update();
        drive.update();

        for (HwServo servo : servos) {
            servo.update();
        }

        clearBulkCache();
    }

    public void update(boolean usePinpoint) {
        if (usePinpoint) {
            pinpoint.update();
        }

        update();
    }

    public static String allianceColorToString(AllianceColor allianceColor) {
        if (allianceColor == AllianceColor.Red) {
            return "red";
        } else if (allianceColor == AllianceColor.Blue) {
            return "blue";
        }

        return "none";
    }

    public boolean isSpecimen() {
        return specimen;
    }

    public void setSpecimen(boolean specimen) {
        this.specimen = specimen;
    }

    public CycleState getCycleState() {
        return cycleState;
    }

    public void setCycleState(CycleState cycleState) {
        this.cycleState = cycleState;
    }

    public String allianceColorToString() {
        return allianceColorToString(allianceColor);
    }

    public static String cycleStateToString(CycleState state) {
        if (state == CycleState.GIVE_TO_HUMAN_PLAYER) {
            return "GIVE_TO_HUMAN_PLAYER";
        } else if (state == CycleState.TRANSFER) {
            return "TRANSFER";
        } else if (state == CycleState.SAMPLE_INTAKE) {
            return "SAMPLE_INTAKE";
        } else if (state == CycleState.NEUTRAL) {
            return "NEUTRAL";
        } else if (state == CycleState.LOW_BASKET_DEPO) {
            return "LOW_BASKET_DEPO";
        } else if (state == CycleState.SPECIMEN_INTAKE) {
            return "SPECIMEN_INTAKE";
        } else if (state == CycleState.SPECIMEN_DEPO) {
            return "SPECIMEN_DEPO";
        } else {
            return "HIGH_BASKET_DEPO";
        }
    }

    public String cycleStateToString() {
        return cycleStateToString(cycleState);
    }

    public boolean correctColor(ITDColorSensor.DetectionColor detectionColor) {
        if (detectionColor == ITDColorSensor.DetectionColor.Yellow) {
            return true;
        } else if (detectionColor == ITDColorSensor.DetectionColor.None) {
            return false;
        } else if ((detectionColor == ITDColorSensor.DetectionColor.Red && allianceColor == AllianceColor.Red) || (detectionColor == ITDColorSensor.DetectionColor.Blue || allianceColor == AllianceColor.Blue)) {
            return true;
        } else {
            return false;
        }
    }

    public ITDColorSensor.DetectionColor allianceColorToDetectionColor() {
        if (allianceColor == AllianceColor.Red) {
            return ITDColorSensor.DetectionColor.Red;
        } else if (allianceColor == AllianceColor.Blue) {
            return ITDColorSensor.DetectionColor.Blue;
        } else {
            return ITDColorSensor.DetectionColor.None;
        }
    }

    public boolean isAllianceSpecificIntakeOnly() {
        return allianceSpecificIntakeOnly;
    }

    public void setAllianceSpecificIntakeOnly(boolean allianceSpecificIntakeOnly) {
        this.allianceSpecificIntakeOnly = allianceSpecificIntakeOnly;
    }

    public void swapAllianceSpecificIntakeOnly() {
        allianceSpecificIntakeOnly = !allianceSpecificIntakeOnly;

        if (allianceSpecificIntakeOnly) {
            specimen = true;
        }
    }
}
