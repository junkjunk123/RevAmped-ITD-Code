package revAmped.components.CenterStageRobot.Mechanisms;

import com.qualcomm.hardware.bosch.BHI260IMU;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import java.util.ArrayList;
import java.util.List;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwSlides;
import revAmped.components.Hardware.HwSwitch;
import revAmped.config.CenterStageConstants;
import revAmped.components.Hardware.HwLed;

public class AutoRedRobotRevAmpedCS {
    protected Telemetry telemetry;

    public final DcMotorEx driveLeftFront;
    public final DcMotorEx driveLeftBack;
    public final DcMotorEx driveRightFront;
    public final DcMotorEx driveRightBack;
    public final HwSlides slides;
    public final HwSlides hslides;
    public final AnalogInput intakeTwoBarAnalog;
    public final AnalogInput intakeSensor;
//    public final Encoder encoderLeft;
//    public final Encoder encoderRight;
//    public final Encoder encoderFront;

    public final HwMotor intake;
    public final HwServo intakeDoor;

    public final HwServo intakeTilt;

    public final HwServo twoBar;
    public final HwServo depoFClaw;
    public final HwServo depoBClaw;
    public final HwServo depoTurn;
    public final HwServo intakeTwoBar;
    public final HwServo droneLauncher;
    public final HwServo purplePixelDropper;
    public final HwServo hang;

    public final HwSwitch slideSwitch;
    public final HwSwitch hSwitch;
    public final AnalogInput RightUltrasonicSensor;
//    public final AnalogInput BackUltrasonicSensor;

    public List<HwServo> servos = new ArrayList<>();

    public BHI260IMU imu;

    public List<LynxModule> allHubs;
    public SampleMecanumDrive drive;
    public static final String[] LED_COLORS = new String[] {
            "blue",
            "white",
            "yellow",
            "red",
            "green",
    };
    public final HwLed[] leds = new HwLed[5];
    public AutoRedRobotRevAmpedCS(OpMode op) {
        int numberMissing = 0;
        HardwareMap hardwareMap = op.hardwareMap;
        this.telemetry = op.telemetry;

        hardwareMap.logDevices();

        allHubs = hardwareMap.getAll(LynxModule.class);

        DcMotorEx driveLeftFront = null;
        try {
            driveLeftFront = hardwareMap.get(DcMotorEx.class, "motor_lf");
        } catch (Exception e) {
            RobotLog.e("missing: motor_lf " + e.getMessage());
            telemetry.addLine("missing: motor lf");
            numberMissing++;
        }
        this.driveLeftFront = driveLeftFront;


        DcMotorEx driveLeftBack = null;
        try {
            driveLeftBack = hardwareMap.get(DcMotorEx.class, "motor_lb");
        } catch (Exception e) {
            RobotLog.e("missing: motor_lb " + e.getMessage());
            telemetry.addLine("missing: motor lb");
            numberMissing++;
        }
        this.driveLeftBack = driveLeftBack;

        DcMotorEx driveRightFront = null;
        try {
            driveRightFront = hardwareMap.get(DcMotorEx.class, "motor_rf");
        } catch (Exception e) {
            RobotLog.e("missing: motor_rf " + e.getMessage());
            telemetry.addLine("missing: motor rf");
            numberMissing++;
        }
        this.driveRightFront = driveRightFront;

        DcMotorEx driveRightBack = null;
        try {
            driveRightBack = hardwareMap.get(DcMotorEx.class, "motor_rb");
        } catch (Exception e) {
            RobotLog.e("missing: motor_rb" + e.getMessage());
            telemetry.addLine("missing: motor rb");
            numberMissing++;
        }
        this.driveRightBack = driveRightBack;

//        Encoder leftFront = null;
//        try {
//            leftFront = new Encoder(hardwareMap.get(DcMotorEx.class, "leftEncoder"));
//        } catch (Exception e) {
//            RobotLog.e("missing: left encoder " + e.getMessage());
//            telemetry.addLine("missing: left encoder");
//            numberMissing++;
//        }
//        this.encoderLeft = leftFront;
//
//       Encoder rightBack = null;
//        try {
//            rightBack = new Encoder(hardwareMap.get(DcMotorEx.class, "rightEncoder"));
//        } catch (Exception e) {
//            RobotLog.e("missing: right encoder " + e.getMessage());
//            telemetry.addLine("missing: right encoder");
//            numberMissing++;
//        }
//        this.encoderRight = rightBack;
//
//        Encoder frontEncoder = null;
//        try {
//            frontEncoder = new Encoder(hardwareMap.get(DcMotorEx.class, "frontEncoder"));
//        } catch (Exception e) {
//            RobotLog.e("missing: front encoder " + e.getMessage());
//            telemetry.addLine("missing: front encoder");
//            numberMissing++;
//        }
//        this.encoderFront = frontEncoder;

        HwMotor intake = null;
        try {
            intake = new HwMotor(hardwareMap,
                    "intake",
                    DcMotor.Direction.REVERSE);
        } catch (Exception e) {
            RobotLog.e("missing: intake " + e.getMessage());
            telemetry.addLine("missing: intake");
            numberMissing++;
        }
        this.intake = intake;

        HwServo hang = null;
        try {
            hang = new HwServo(hardwareMap,
                    "hang",
                    CenterStageConstants.HANGDOWN);
            servos.add(hang);
        } catch (Exception e) {
            RobotLog.e("missing: hang");
            telemetry.addLine("missing: hang");
            numberMissing++;
        }
        this.hang = hang;

        HwServo depoFClaw = null;
        try {
            depoFClaw = new HwServo(hardwareMap,
                    "depoFClaw",
                    CenterStageConstants.DEPO_FCLAW_OPEN);
            servos.add(depoFClaw);
        } catch (Exception e) {
            RobotLog.e("missing: depoFClaw");
            telemetry.addLine("missing: depoFClaw");
            numberMissing++;
        }
        this.depoFClaw = depoFClaw;

        HwServo depoBClaw = null;
        try {
            depoBClaw = new HwServo(hardwareMap,
                    "depoBClaw",
                    CenterStageConstants.DEPO_BCLAW_OPEN);
            servos.add(depoBClaw);
        } catch (Exception e) {
            RobotLog.e("missing: depoBClaw");
            telemetry.addLine("missing: depoBCLaw");
            numberMissing++;
        }
        this.depoBClaw = depoBClaw;

        HwServo depoTurn = null;
        try {
            depoTurn = new HwServo(hardwareMap,
                    "depoTurn",
                    CenterStageConstants.DEPO_TURN_INIT);
            servos.add(depoTurn);
        } catch (Exception e) {
            RobotLog.e("missing: depoTurn");
            telemetry.addLine("missing: depoTurn");
            numberMissing++;
        }
        this.depoTurn = depoTurn;

        HwServo intakeDoor = null;
        try {
            intakeDoor = new HwServo(hardwareMap,
                    "intakeDoor",
                    CenterStageConstants.INTAKE_DOOR_CLOSE);
            servos.add(intakeDoor);
        } catch (Exception e) {
            RobotLog.e("missing: intakeDoor");
            telemetry.addLine("missing: intakeDoor");
            numberMissing++;
        }
        this.intakeDoor = intakeDoor;

        HwServo intakeTilt = null;
        try {
            intakeTilt = new HwServo(hardwareMap,
                    "intakeTilt",
                    CenterStageConstants.INTAKE_TILT_DEPO);
            servos.add(intakeTilt);
        } catch (Exception e) {
            RobotLog.e("missing: intakeTilt");
            telemetry.addLine("missing: intakeTilt");
            numberMissing++;
        }
        this.intakeTilt = intakeTilt;

        HwServo twoBar = null;
        try {
            twoBar = new HwServo(hardwareMap,
                    "two_bar", CenterStageConstants.TWOBAR_IN);
            servos.add(twoBar);
        } catch (Exception e) {
            RobotLog.e("missing: two_bar");
            telemetry.addLine("missing: two_bar");
            numberMissing++;
        }
        this.twoBar = twoBar;

        HwServo intakeTwoBar = null;
        try {
            intakeTwoBar = new HwServo(hardwareMap,
                    "intakeTwoBar", CenterStageConstants.INTAKE_TWOBAR_IN);
            servos.add(intakeTwoBar);
        } catch (Exception e) {
            RobotLog.e("missing: intakeTwoBar");
            telemetry.addLine("missing: intakeTwoBar");
            numberMissing++;
        }
        this.intakeTwoBar = intakeTwoBar;

        HwServo droneLauncher = null;
        try {
            droneLauncher = new HwServo(hardwareMap,
                    "droneLauncher", CenterStageConstants.DRONE_REST);
            servos.add(droneLauncher);
        } catch (Exception e) {
            RobotLog.e("missing: droneLauncher");
            telemetry.addLine("missing: droneLauncher");
            numberMissing++;
        }
        this.droneLauncher = droneLauncher;

        HwServo purplePixelDropper = null;
        try {
            purplePixelDropper = new HwServo(hardwareMap,
                    "purplePixelDropper",CenterStageConstants.PURPLERIGHTIN);
            servos.add(purplePixelDropper);
        } catch (Exception e) {
            RobotLog.e("missing: purplePixelDropper");
            telemetry.addLine("missing: purplePixelDropper");
            numberMissing++;
        }
        this.purplePixelDropper = purplePixelDropper;

        HwSwitch slideSwitch = null;
        try {
            slideSwitch = new HwSwitch(hardwareMap,
                    "slide_switch",
                    true, true);
        } catch (Exception e) {
            RobotLog.e("missing: slideSwitch" + e.getMessage());
            numberMissing++;
        }
        this.slideSwitch = slideSwitch;

        HwSwitch hSwitch = null;
        try {
            hSwitch = new HwSwitch(hardwareMap,
                    "hSwitch",
                    true, true);
        } catch (Exception e) {
            RobotLog.e("missing: hSwitch" + e.getMessage());
            numberMissing++;
        }
        this.hSwitch = hSwitch;

        HwSlides slides = null;
        try {
            slides = new HwSlides(hardwareMap,
                    "slides",
                    DcMotor.Direction.FORWARD, this.slideSwitch);
        } catch (Exception e) {
            RobotLog.e("missing: slides " + e.getMessage());
            telemetry.addLine("missing: slides");
            numberMissing++;
        }
        this.slides = slides;

        HwSlides hslides = null;
        try {
            hslides = new HwSlides(hardwareMap,
                    "hslides",
                    DcMotor.Direction.FORWARD, this.hSwitch);
        } catch (Exception e) {
            RobotLog.e("missing: hslides " + e.getMessage());
            telemetry.addLine("missing: hslides");
            numberMissing++;
        }
        this.hslides = hslides;

        try{
            imu = hardwareMap.get(BHI260IMU.class, "imu");
            IMU.Parameters parameters = new IMU.Parameters(
                    new RevHubOrientationOnRobot(
                            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                            RevHubOrientationOnRobot.UsbFacingDirection.DOWN
                    )
            );
            imu.initialize(parameters);
        }catch (Exception e) {
            telemetry.addData("imu", "missing");
            telemetry.update();
            RobotLog.e("missing: imu" + e.getMessage());
            numberMissing++;
        }

        this.drive = createDrive(hardwareMap);

        if (numberMissing > 0) {
            telemetry.addData("Missing Devices", numberMissing);
        }
        telemetry.update();

        intakeTwoBarAnalog = hardwareMap.get(AnalogInput.class,"intakeTwo-BarAnalog");
        intakeSensor = hardwareMap.get(AnalogInput.class, "intakeSensor");

        try {
            for (int i = 0; i < 5; i++) {
                leds[i] = new HwLed(hardwareMap, LED_COLORS[i]);
            }
        } catch (Exception e) {
            RobotLog.e("missing: led strip");
            numberMissing++;
        }

        RightUltrasonicSensor = hardwareMap.get(AnalogInput.class,"RightUltrasonicSensor");
//        BackUltrasonicSensor = hardwareMap.get(AnalogInput.class,"BackUltrasonicSensor");
    }

    /**
     * Robot and sensor shut down
     */
    public void close() {
        RobotLog.vv("Close", "Stopped");
    }
    /**
     * subclass override this method
     *
     * @return Drive
     */
    protected SampleMecanumDrive createDrive(HardwareMap hardwareMap) {
        resetDriveMotorEncoders();
        //TODO: create SampleMecanumDrive
        return new SampleMecanumDrive(hardwareMap);
    }

    /**
     * initialize swerve drive
     *
     * @return TankDriveDrive
     */
    public SampleMecanumDrive getMecanumDrive(HardwareMap hardwareMap) {
        if(this.drive == null){
            this.drive = createDrive(hardwareMap);
        }
        return this.drive;
    }

    public void resetDriveMotorEncoders(){

//        driveLeftFront.re
//        driveLeftBack.resetEncoder();
//        driveRightFront.resetEncoder();
//        driveRightBack.resetEncoder();
//        encoderLeft.reset();
//        encoderRight.reset();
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
}