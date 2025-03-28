package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms;

import com.pedropathing.localization.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoClawServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoTurretServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepoWristServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.PinpointGyro;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.VHSlides;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.vSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang.DriveTrainHangServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang.PTOServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang.TeleOpMecanumDrive;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDColorSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.ColorSensorPrototypes.ITDI2CBrushlandSensor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarTiltServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.IntakeFourbarArmServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.TrapdoorServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideLockServo;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake.hSlideMotor;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Webcam.ITDWebcam;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.AllianceColorInstance;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDRevAmpedOpMode;

import java.util.ArrayList;
import java.util.List;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.DelayManager;
import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.Hardware.HwAnalogEncoder;
import revAmped.components.Hardware.Robot;

public class RobotRevampedITD extends Robot {
    public enum OpModeType implements Robot.OpModeType {
        TELEOP,
        SAMPLE_AUTO,
        SPECIMEN_AUTO,
        TELEOP_TEST,
        AUTO_TEST;

        @Override
        public boolean isTeleOp() {
            return this == TELEOP || this == TELEOP_TEST;
        }

        @Override
        public boolean isAuto() {
            return this == SAMPLE_AUTO || this == SPECIMEN_AUTO || this == AUTO_TEST;
        }

        @Override
        public boolean isTest() {
            return this == TELEOP_TEST || this == AUTO_TEST;
        }
    }

    public static Telemetry telemetry;

    public List<LynxModule> allHubs;

    public IntakeFourbarArmServo intakeArm;
    public IntakeFourbarTiltServo intakeTilt;

    public TrapdoorServo intakeTrapdoor;

    public HwMotor intake;
    public hSlideMotor hslides;
    public hSlideLockServo hslideLock;
    public vSlideMotor vslides;

    public HwSwitch hSwitch;
    public HwSwitch vSwitch;

    public VHSlides VHSlide;

    public DepoArmServo depoArm; //Primary arm motion - changes between basket and specimen position
    public DepoTiltServo depoTilt; //Up and down motion
    public DepoWristServo depoWrist; //Side to side motion
    public DepoClawServo depoClaw;
    public DepoTurretServo depoTurret;

    public PTOServo ptoServo;
    //public DriveTrainHangServo hang;

    public PinpointGyro pinpoint;

    public ITDI2CBrushlandSensor colorSensor;

    public final ITDWebcam limelight = null;

    public TeleOpMecanumDrive drive;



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
        SPECIMEN_DEPO_DOWN_CLIP,
        SPECIMEN_DEPO_STRAIGHT_CLIP,
        HANG
    }

    private CycleState cycleState = CycleState.NEUTRAL;
    private boolean allianceSpecificIntakeOnly = false;

    public static String[] servoTypes = new String[] {"hlock","intakeTilt","intakeTrapdoor","intakeArm","VHSlide","depoClaw","PTO","slideHang","depoArm","depoWrist","depoTilt","depoTurret"};

    private ITDRevAmpedOpMode opMode;
    private OpModeType opModeType;

    public RobotRevampedITD(OpMode op) {
        this(op, new DelayManager());
    }

    public RobotRevampedITD(ITDRevAmpedOpMode op) {
        this(op, AllianceColor.None);
    }

    public RobotRevampedITD(ITDRevAmpedOpMode op, AllianceColor allianceColor) {
        this(op, allianceColor, new Pose());
    }

    public RobotRevampedITD(OpMode op, DelayManager delays) {
        this(op, OpModeType.TELEOP_TEST, AllianceColor.None, new Pose(), delays);
    }

    public RobotRevampedITD(OpMode op, OpModeType opModeType) {
        this(op, opModeType, AllianceColor.None, new DelayManager());
    }

    public RobotRevampedITD(OpMode op, OpModeType opModeType, AllianceColor allianceColor, DelayManager delays) {
        this(op, opModeType, allianceColor, new Pose(), delays);
    }

    public RobotRevampedITD(OpMode op, OpModeType opModeType, AllianceColor allianceColor, Pose startPose, DelayManager delays) {
        super(op,opModeType, delays, allianceColor);
        this.allianceColor = allianceColor;
        int numberMissing = 0;
        HardwareMap hardwareMap = op.hardwareMap;
        RobotRevampedITD.telemetry = op.telemetry;
        opMode = null;
        this.opModeType = opModeType;

        hardwareMap.logDevices();

        allHubs = hardwareMap.getAll(LynxModule.class);

        numberMissing = autoInit(numberMissing, op, startPose, true);
        numberMissing = initSensors(hardwareMap, numberMissing, true);
        numberMissing = initializeServos(op, numberMissing, delays);
        numberMissing = initMotors(numberMissing, hardwareMap, delays);

        setBulkReadManual();

        if (numberMissing > 0) {
            telemetry.addData("Missing Devices", numberMissing);
        }
        telemetry.update();
    }

    public RobotRevampedITD(ITDRevAmpedOpMode op, AllianceColor allianceColor, Pose startPose) {
        super(op,op.getOpModeType(),op.scheduler.delays,allianceColor);
        this.allianceColor = allianceColor;
        int numberMissing = 0;
        HardwareMap hardwareMap = op.hardwareMap;
        RobotRevampedITD.telemetry = op.telemetry;
        opMode = op;
        opModeType = opMode.getOpModeType();

        hardwareMap.logDevices();

        allHubs = hardwareMap.getAll(LynxModule.class);

        numberMissing = autoInit(numberMissing, op, startPose, true);
        numberMissing = initSensors(hardwareMap, numberMissing, true);

        if (opModeType != OpModeType.TELEOP) {
            numberMissing = initializeServos(op, numberMissing, op.scheduler.delays);
        }

        numberMissing = initMotors(numberMissing, hardwareMap, op.scheduler.delays);

        setBulkReadManual();

        if (numberMissing > 0) {
            telemetry.addData("Missing Devices", numberMissing);
        }
        telemetry.update();
    }

    public int autoInit(int numberMissing, OpMode op, Pose startPose, boolean useI2C) {
        if (useI2C && opModeType != OpModeType.SAMPLE_AUTO && opModeType != OpModeType.SPECIMEN_AUTO) {
            PinpointGyro pinpoint = null;
            try {
                pinpoint = new PinpointGyro(op.hardwareMap, "pinpoint", startPose);
            } catch (Exception e) {
                RobotLog.e("missing: pinpoint" + e.getMessage());
                telemetry.addLine("missing: pinpoint");
                numberMissing++;
            }
            this.pinpoint = pinpoint;
        }

        if (isAuto()) {
            drive = null;
        } else {
            drive = new TeleOpMecanumDrive(op, pinpoint, ITDConstants.DIRECTIONS);
        }

        return numberMissing;
    }

    public int initMotors(int numberMissing, HardwareMap hardwareMap, DelayManager delays) {
        HwMotor intake = null;
        try {
            intake = new HwMotor(hardwareMap, "intake", DcMotorSimple.Direction.REVERSE);
        } catch (Exception e) {
            RobotLog.e("missing: intake" + e.getMessage());
            telemetry.addLine("missing: intake");
            numberMissing++;
        }
        this.intake = intake;

        HwSlide leftMotor = null;
        try {
            leftMotor = new HwSlide(hardwareMap, "vslideMotorLeft", DcMotorSimple.Direction.REVERSE, vSwitch);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorLeft" + e.getMessage());
            telemetry.addLine("missing: vslideMotorLeft");
            numberMissing++;
        }

        HwSlide rightMotor = null;
        try {
            rightMotor = new HwSlide(hardwareMap, "vslideMotorRight", DcMotorSimple.Direction.FORWARD, vSwitch);
        } catch (Exception e) {
            RobotLog.e("missing: vslideMotorRight" + e.getMessage());
            telemetry.addLine("missing: vslideMotorRight");
            numberMissing++;
        }

        vslides = new vSlideMotor(leftMotor, rightMotor, vSwitch, true, delays);

        if (opModeType != OpModeType.TELEOP) {
            hSlideMotor hslides = null;
            try {
                hslides = new hSlideMotor(hardwareMap, "hslides", DcMotorSimple.Direction.FORWARD, this.hSwitch, this::getCycleState, this.depoClaw, delays, true, hslideLock);
            } catch (Exception e) {
                RobotLog.e("missing: hslides" + e.getMessage());
                telemetry.addLine("missing: hslides");
                numberMissing++;
            }
            this.hslides = hslides;
        }

        return numberMissing;
    }

    public RobotRevampedITD(ITDRevAmpedOpMode op, boolean initMotors, boolean initServos, boolean initSensors, boolean autoInit) {
        super(op,op.getOpModeType(),op.scheduler.delays,AllianceColor.None);
        this.allianceColor = AllianceColor.None;
        int numberMissing = 0;
        HardwareMap hardwareMap = op.hardwareMap;
        this.telemetry = op.telemetry;
        opMode = op;
        opModeType = opMode.getOpModeType();

        hardwareMap.logDevices();

        allHubs = hardwareMap.getAll(LynxModule.class);

        if (autoInit) {
            numberMissing = autoInit(numberMissing, op, new Pose(), initSensors);
        }

        numberMissing = initSensors(hardwareMap, numberMissing, initSensors);

        if (initServos) {
            numberMissing = initializeServos(op, numberMissing, op.scheduler.delays);
        }

        if (initMotors) {
            numberMissing = initMotors(numberMissing, hardwareMap, op.scheduler.delays);
        }

        setBulkReadManual();

        if (numberMissing > 0) {
            telemetry.addData("Missing Devices", numberMissing);
        }
        telemetry.update();
    }

    public int initSensors(HardwareMap hardwareMap, int numberMissing, boolean useI2C) {
        HwSwitch vSwitch = null;
        try {
            vSwitch = new HwSwitch(hardwareMap, "vswitch", true, false);
        } catch (Exception e) {
            RobotLog.e("missing: vSwitch" + e.getMessage());
            telemetry.addLine("missing: vSwitch");
            numberMissing++;
        }
        this.vSwitch = vSwitch;

        HwSwitch hSwitch = null;
        try {
            hSwitch = new HwSwitch(hardwareMap,
                    "hswitch", true, true);
        } catch (Exception e) {
            RobotLog.e("missing: hswitch" + e.getMessage());
            telemetry.addLine("missing: hswitch");
            numberMissing++;
        }
        this.hSwitch = hSwitch;

        /*
        HwSwitch pin0 = null;
        try {
            pin0 = new HwSwitch(hardwareMap, "pin0",true, false);
        } catch (Exception e) {
            RobotLog.e("missing: colorpin0" + e.getMessage());
            telemetry.addLine("missing: colorpin0");
            numberMissing++;
        }

        HwSwitch pin1 = null;
        try {
            pin1 = new HwSwitch(hardwareMap, "pin1",true, false);
        } catch (Exception e) {
            RobotLog.e("missing: colorpin1" + e.getMessage());
            telemetry.addLine("missing: colorpin1");
            numberMissing++;
        }

        ITDBrushlandColorSensor primaryColor = new ITDBrushlandColorSensor(pin0, pin1);

        HwSwitch pin2 = null;
        try {
            pin2 = new HwSwitch(hardwareMap, "pin2",true, false);
        } catch (Exception e) {
            RobotLog.e("missing: colorpin2" + e.getMessage());
            telemetry.addLine("missing: colorpin2");
            numberMissing++;
        }

        HwSwitch pin3 = null;
        try {
            pin3 = new HwSwitch(hardwareMap, "pin3",true, false);
        } catch (Exception e) {
            RobotLog.e("missing: colorpin3" + e.getMessage());
            telemetry.addLine("missing: colorpin3");
            numberMissing++;
        }

        ITDBrushlandColorSensor secondaryColor = new ITDBrushlandColorSensor(pin2, pin3);

         */

        if (useI2C) {
            ITDI2CBrushlandSensor rightColorSensor = null;
            try {
                rightColorSensor = new ITDI2CBrushlandSensor(hardwareMap, "Color2");
            } catch (Exception e) {
                RobotLog.e("missing: colorSensor2" + e.getMessage());
                telemetry.addLine("missing: colorSensor2");
                numberMissing++;
            }
            this.colorSensor = rightColorSensor;
        }

        return numberMissing;
    }

    public boolean isAuto() {
        return opModeType == OpModeType.SAMPLE_AUTO || opModeType == OpModeType.SPECIMEN_AUTO || opModeType == OpModeType.AUTO_TEST;
    }

    public boolean isTest() {
        return opModeType == OpModeType.TELEOP_TEST || opModeType == OpModeType.AUTO_TEST;
    }

    public void init() {
        if (opMode != null) {
            HardwareMap hardwareMap = opMode.hardwareMap;

            if (opModeType == OpModeType.TELEOP) {
                initializeServos(opMode, 0, opMode.scheduler.delays);

                hSlideMotor hslides = null;
                try {
                    hslides = new hSlideMotor(hardwareMap, "hslides", DcMotorSimple.Direction.FORWARD, this.hSwitch, this::getCycleState, this.depoClaw, opMode.scheduler.delays, true, hslideLock);
                } catch (Exception e) {
                    RobotLog.e("missing: hslides" + e.getMessage());
                    telemetry.addLine("missing: hslides");
                }
                this.hslides = hslides;
            }
        }

        hslides.hslideInit();
        //vslides.vslideInit();
        intake.stop();

        if (opModeType == OpModeType.TELEOP) {
            hslideLock.close();
            ptoServo.stop();
            intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
            intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
            intakeTrapdoor.close();
            depoClaw.open();
            depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
            depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
            VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
        }

        if (limelight != null) {
            limelight.webcam.pause();
        }
    }

    public int initializeServos(OpMode op, int numberMissing, DelayManager delays) {
        HardwareMap hardwareMap = op.hardwareMap;
        this.telemetry = op.telemetry;

        hSlideLockServo slideLock = null;
        try {
            slideLock = new hSlideLockServo(hardwareMap, "hlock");
        } catch (Exception e) {
            RobotLog.e("missing: hlock" + e.getMessage());
            telemetry.addLine("missing: hlock");
            numberMissing++;
        }
        this.hslideLock = slideLock;
        servos.add(hslideLock);

        IntakeFourbarArmServo intakeFourbarArm = null;
        try {
            intakeFourbarArm = new IntakeFourbarArmServo(hardwareMap, "intakeArm");
        } catch (Exception e) {
            RobotLog.e("missing: twobar" + e.getMessage());
            telemetry.addLine("missing: twobar");
            numberMissing++;
        }
        this.intakeArm = intakeFourbarArm;
        servos.add(this.intakeArm);

        IntakeFourbarTiltServo intakeFourbarTilt = null;
        try {
            intakeFourbarTilt = new IntakeFourbarTiltServo(hardwareMap, "intakeTilt");
        } catch (Exception e) {
            RobotLog.e("missing: fourbar" + e.getMessage());
            telemetry.addLine("missing: fourbar");
            numberMissing++;
        }
        this.intakeTilt = intakeFourbarTilt;
        servos.add(this.intakeTilt);

        TrapdoorServo intakeTrapdoor = null;
        try {
            intakeTrapdoor = new TrapdoorServo(hardwareMap, "intakeTrapdoor",delays);
        } catch (Exception e) {
            RobotLog.e("missing: intakeTrapdoor" + e.getMessage());
            telemetry.addLine("missing: intakeTrapdoor");
            numberMissing++;
        }
        this.intakeTrapdoor = intakeTrapdoor;
        servos.add(this.intakeTrapdoor);

        DepoWristServo depoWrist = null;
        try {
            depoWrist = new DepoWristServo(hardwareMap, "depoWrist");
        } catch (Exception e) {
            RobotLog.e("missing: depoWrist" + e.getMessage());
            telemetry.addLine("missing : depoWrist");
        }
        this.depoWrist = depoWrist;
        servos.add(this.depoWrist);

        HwSwitch clawSwitch = null;
        try {
            clawSwitch = new HwSwitch(hardwareMap, "clawSwitch", true, true);
        } catch (Exception e) {
            RobotLog.e("missing: clawSwitch" + e.getMessage());
            telemetry.addLine("missing: clawSwitch");
            numberMissing++;
        }

        DepoClawServo depoClaw = null;
        try {
            depoClaw = new DepoClawServo(hardwareMap, "depoClaw", clawSwitch);
        } catch (Exception e) {
            RobotLog.e("missing: depoClaw" + e.getMessage());
            telemetry.addLine("missing: depoClaw");
            numberMissing++;
        }
        this.depoClaw = depoClaw;
        servos.add(this.depoClaw);

        HwAnalogEncoder armVoltage = null;
        try {
            armVoltage = new HwAnalogEncoder(hardwareMap, "armVoltage");
        } catch (Exception e) {
            RobotLog.e("missing: armVoltage" + e.getMessage());
            telemetry.addLine("missing: armVoltage");
            numberMissing++;
        }

        DepoArmServo depoArm = null;
        try {
            depoArm = new DepoArmServo(hardwareMap, "depoArm", true, armVoltage);
        } catch (Exception e) {
            RobotLog.e("missing: depoArm" + e.getMessage());
            telemetry.addLine("missing: depoArm");
            numberMissing++;
        }
        this.depoArm = depoArm;
        //servos.add(this.depoArm);

        HwAnalogEncoder turretVoltage = null;
        try {
            turretVoltage = new HwAnalogEncoder(hardwareMap, "turretVoltage");
        } catch (Exception e) {
            RobotLog.e("missing: turretVoltage" + e.getMessage());
            telemetry.addLine("missing: turretVoltage");
            numberMissing++;
        }

        DepoTurretServo depoTurret = null;
        try {
            depoTurret = new DepoTurretServo(hardwareMap, "depoTurret", turretVoltage);
        } catch (Exception e) {
            RobotLog.e("missing: depoTurret" + e.getMessage());
            telemetry.addLine("missing: depoTurret");
            numberMissing++;
        }
        this.depoTurret = depoTurret;
        servos.add(this.depoTurret);

        DepoTiltServo depoTilt = null;
        try {
            depoTilt = new DepoTiltServo(hardwareMap, "depoTilt");
        } catch (Exception e) {
            RobotLog.e("missing: depoTilt" + e.getMessage());
            telemetry.addLine("missing : depoArm");
            numberMissing++;
        }
        this.depoTilt = depoTilt;
        servos.add(this.depoTilt);

        HwAnalogEncoder MGNVoltage = null;
        try {
            MGNVoltage = new HwAnalogEncoder(hardwareMap, "MGNVoltage");
        } catch (Exception e) {
            RobotLog.e("missing: MGNVoltage" + e.getMessage());
            telemetry.addLine("missing : MGNVoltage");
            numberMissing++;
        }

        VHSlides VHSlide = null;
        try {
            VHSlide = new VHSlides(hardwareMap, "VHSlide", MGNVoltage);
        } catch (Exception e) {
            RobotLog.e("missing: VHSlide" + e.getMessage());
            telemetry.addLine("missing : VHSlide");
            numberMissing++;
        }
        this.VHSlide = VHSlide;
        servos.add(this.VHSlide);

        PTOServo ptoServo = null;
        try {
            ptoServo = new PTOServo(hardwareMap, "pto");
        } catch (Exception e) {
            RobotLog.e("missing: ptoServo" + e.getMessage());
            telemetry.addLine("missing: ptoServo");
            numberMissing++;
        }
        this.ptoServo = ptoServo;
        servos.add(ptoServo);

        /*
        DriveTrainHangServo driveTrainHangServo = null;
        try {
            driveTrainHangServo = new DriveTrainHangServo(hardwareMap, "dtHang");
        } catch (Exception e) {
            RobotLog.e("missing: hangServo" + e.getMessage());
            telemetry.addLine("missing: hangServo");
            numberMissing++;
        }
        this.hang = driveTrainHangServo;

         */

        if (opModeType != OpModeType.TELEOP) {
            hslideLock.open();
            ptoServo.stop();
            intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
            intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
            intakeTrapdoor.open();
            depoClaw.close();
            depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
            depoTurret.setCurrentState(DepoTurretServo.TurretState.NEUTRAL);
            VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);

            if (!isTest()) {
                depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL, ITDConstants.DEPO_ARM_AUTO_START);
                depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL, ITDConstants.DEPO_TILT_AUTO_START);
            } else {
                depoArm.setCurrentState(DepoArmServo.ArmState.NEUTRAL);
                depoTilt.setCurrentState(DepoTiltServo.TiltState.NEUTRAL);
            }
        }

        return numberMissing;
    }

    /**
     * set the bulk read mode.  Default to OFF
     *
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
     *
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
        if (limelight != null) {
            limelight.pause();
        }

        vslides.stop();
        hslides.stop();
        drive.setPowers(0,0,0,0);
        intake.stop();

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

    public void retract() {
    }

    public AllianceColor getAllianceColor() {
        return allianceColor;
    }

    @Override
    public String[] getServoTypes() {
        return new String[] {"hlock","intakeTilt","intakeTrapdoor","intakeArm","VHSlide","depoClaw","PTO","slideHang","depoArm","depoWrist","depoTilt","depoTurret"};
    }

    @Override
    public void start() {
        if (opMode != null) {
            HardwareMap hardwareMap = opMode.hardwareMap;

            if (opModeType == OpModeType.TELEOP) {
                initializeServos(opMode, 0, opMode.scheduler.delays);

                hSlideMotor hslides = null;
                try {
                    hslides = new hSlideMotor(hardwareMap, "hslides", DcMotorSimple.Direction.FORWARD, this.hSwitch, this::getCycleState, this.depoClaw, opMode.scheduler.delays, true, hslideLock);
                } catch (Exception e) {
                    RobotLog.e("missing: hslides" + e.getMessage());
                    telemetry.addLine("missing: hslides");
                }
                this.hslides = hslides;
            }
        }
}
    public boolean isRed() {
        return allianceColor == AllianceColor.Red;
    }

    public boolean isBlue() {
        return allianceColor == AllianceColor.Blue;
    }

    public void setAllianceColor(AllianceColor allianceColor) {
        this.allianceColor = allianceColor;
    }

    public void update() {
        clearBulkCache();
        hSwitch.update();
        vSwitch.update();
        colorSensor.update();
        intake.update();
        hslides.update();
        vslides.update();

        for (HwServo servo : servos) {
            servo.update();
        }
    }

    @Override
    public int initServos(OpMode op, int numberMissing) {
        return 0;
    }

    @Override
    public int initMotors(OpMode op, int numberMissing) {
        return 0;
    }

    @Override
    public int initSensors(OpMode op, int numberMissing) {
        return 0;
    }

    @Override
    public int autoInit(OpMode op, int numberMissing) {
        return 0;
    }

    public void update(boolean usePinpoint) {
        clearBulkCache();
        pinpoint.update();
        hSwitch.update();
        vSwitch.update();
        colorSensor.update();
        intake.update();
        hslides.update();
        vslides.update();

        for (HwServo servo : servos) {
            servo.update();
        }
    }

    public void update(boolean usePinpoint, boolean useI2C) {
        clearBulkCache();
        if (usePinpoint) {
            pinpoint.update();
        }
        hSwitch.update();
        vSwitch.update();
        if (useI2C) {
            colorSensor.update();
        }
        intake.update();
        hslides.update();
        vslides.update();

        for (HwServo servo : servos) {
            servo.update();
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
        } else if (state == CycleState.SPECIMEN_DEPO_DOWN_CLIP) {
            return "SPECIMEN_DEPO_DOWN_CLIP";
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
        } else return (detectionColor == ITDColorSensor.DetectionColor.Red && allianceColor == AllianceColor.Red) || (detectionColor == ITDColorSensor.DetectionColor.Blue && allianceColor == AllianceColor.Blue);
    }

    public boolean correctColor() {
        return correctColor(colorSensor.getColor());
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

    public void intake() {
        intakeTrapdoor.close();
        intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.INTAKE);
        intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.INTAKE);
        setCycleState(CycleState.SAMPLE_INTAKE);
        intake.setPower(1f);
    }

    public void intake(int hslidePos) {
        hslides.runToPosition(hslidePos);
        intakeTrapdoor.close();
        intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.INTAKE);
        intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.INTAKE);
        setCycleState(CycleState.SAMPLE_INTAKE);
        intake.setPower(1f);
    }

    public void transfer(Runnable action) {
        depoClaw.open();
        depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
        intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
        intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
        if (opMode != null) {
            opMode.scheduler.add(new Delay(150, () -> hslides.retract(() -> {
                opMode.scheduler.add(new Delay(50, () -> intake.setPower(0f)));
                opMode.scheduler.add(new Delay(200, () -> {
                    depoClaw.looseClose();
                    setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                    action.run();
                }));
            })));
        }
    }

    public void transfer() {
        depoClaw.open();
        depoWrist.setCurrentState(DepoWristServo.WristState.TRANSFER);
        setCycleState(RobotRevampedITD.CycleState.TRANSFER);
        depoArm.setCurrentState(DepoArmServo.ArmState.TRANSFER);
        depoTilt.setCurrentState(DepoTiltServo.TiltState.TRANSFER);
        VHSlide.setCurrentState(VHSlides.MGNState.TRANSFER);
        intakeArm.setCurrentState(IntakeFourbarArmServo.IntakeArmState.TRANSFER);
        intakeTilt.setCurrentState(IntakeFourbarTiltServo.IntakeTiltState.TRANSFER);
        if (opMode != null) {
            opMode.scheduler.add(new Delay(150, () -> hslides.retract(() -> {
                opMode.scheduler.add(new Delay(50, () -> intake.setPower(0f)));
                opMode.scheduler.add(new Delay(200, () -> {
                    depoClaw.looseClose();
                    setCycleState(RobotRevampedITD.CycleState.HIGH_BASKET_DEPO);
                }));
            })));
        }
    }

    public void spitToHumanPlayer() {
        intakeTrapdoor.unlockSample();
        intake.setPower(-0.5f);
    }

    public void giveToHumanPlayer() {

    }

    public void specimenDepo() {

    }

    public void lowBasketDepo() {

    }

    public void highBasketDepo() {

    }

    public void specimenDepoClip() {

    }

    public void specIntakeClampIntoSpecDepo() {

    }

    public OpModeType getOpModeType() {
        return opModeType;
    }

    public void clawToggle() {
        if (depoClaw.getCurrentState() == DepoClawServo.ClawState.OPEN || depoClaw.getCurrentState() == DepoClawServo.ClawState.SPECIMEN_INTAKE_OPEN) {
            closeClaw();
        } else if (getCycleState() != RobotRevampedITD.CycleState.GIVE_TO_HUMAN_PLAYER && getCycleState() != RobotRevampedITD.CycleState.SPECIMEN_INTAKE) {
            depoClaw.open();
        } else {
            depoClaw.specimenIntake();
        }
    }

    public void closeClaw() {
        if (getCycleState() != RobotRevampedITD.CycleState.NEUTRAL && getCycleState() != RobotRevampedITD.CycleState.SAMPLE_INTAKE) {
            if (getCycleState() != RobotRevampedITD.CycleState.TRANSFER) {
                depoClaw.close();
            } else {
                depoClaw.looseClose();
            }
        }
    }
}
