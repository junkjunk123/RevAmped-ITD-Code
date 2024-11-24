package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;


import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchDevice;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.teamcode.RevAmped2024.Utils.sensors.PipelineBlueSide;
import org.firstinspires.ftc.teamcode.RevAmped2024.Utils.sensors.PipelineRedSide;
import org.openftc.easyopencv.OpenCvCamera;

import java.text.DecimalFormat;
import java.util.List;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.Hardware.HwServo;
import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

@TeleOp(name = "CenterStageTester", group = "Test")
@Disabled
public class CenterStageTester extends LinearOpMode {
    private final static float MIN_SERVO_TICK = 1;
    private final static DecimalFormat integerFormatter = new DecimalFormat("######");

    private final static DecimalFormat decimalFormatter = new DecimalFormat("###.##");

    private RobotRevAmpedCS robot;

    private ServoTestInfo[] servoTestInfos;

    private int servoCalibrateCounter = 0;
    private int servoTestCounter = 0;

    public enum ETest {
        NONE,
        SERVO,
        SERVO_CALIBRATE,
        DRIVE,
        ENCODER,
        LED,
        SLIDE,
        GYRO,
        SENSOR,
        SWITCH,
        VOLTAGE,
        CYCLE,
        SLIDECALIBRATE,
        IntakeSensor,
        AUTOMATED,
        DISTANCE;

        private static int numberTests = 0;

        public static ETest getTest(int ordinal) {
            for (ETest e : values()) {
                if (e.ordinal() == ordinal) {
                    return e;
                }
            }

            return NONE;
        }

        public static int getNumberTests() {
            if (numberTests == 0) {
                for (ETest e : values()) {
                    numberTests++;
                }
            }
            return numberTests;
        }
    }

    Button BTN_X = new Button();
    Button BTN_y = new Button();
    Button BTN_b = new Button();
    Button BTM_a = new Button();
    Button BTN_dpad_left = new Button();
    Button BTN_dpad_up = new Button();
    Button BTM_dpad_right = new Button();
    Button BTN_dpad_down = new Button();
    @Override
    public void runOpMode()
            throws InterruptedException {
        robot = new RobotRevAmpedCS(this);
        robot.hslides.resetPosition();
        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        servoTestInfos = new ServoTestInfo[]{
                new ServoTestInfo(robot.intakeDoor, CenterStageConstants.INTAKE_DOOR_OPEN,
                        CenterStageConstants.INTAKE_DOOR_CLOSE),
                new ServoTestInfo(robot.intakeTilt, CenterStageConstants.INTAKE_TILT_DEPO,
                        CenterStageConstants.INTAKE_TILT_UP),
                new ServoTestInfo(robot.intakeTwoBar, CenterStageConstants.INTAKE_TWOBAR_COLLECT,
                        CenterStageConstants.INTAKE_TWOBAR_IN),
                new ServoTestInfo(robot.droneLauncher, CenterStageConstants.DRONE_LAUNCH,
                        CenterStageConstants.DRONE_REST),
                new ServoTestInfo(robot.twoBar, CenterStageConstants.TWOBAR_DEPO,
                        CenterStageConstants.TWOBAR_IN),
                new ServoTestInfo(robot.purplePixelDropper, CenterStageConstants.PURPLELEFTOUT,
                        CenterStageConstants.PURPLELEFTIN,CenterStageConstants.PURPLERIGHTIN,CenterStageConstants.PURPLERIGHTOUT,CenterStageConstants.PURPLERIGHTIN),
                new ServoTestInfo(robot.hang, CenterStageConstants.HANGDOWN,
                        CenterStageConstants.HANGUP),
                new ServoTestInfo(robot.depoBClaw, CenterStageConstants.DEPO_BCLAW_CLOSE,
                        CenterStageConstants.DEPO_BCLAW_OPEN),
                new ServoTestInfo(robot.depoFClaw, CenterStageConstants.DEPO_FCLAW_CLOSE,
                        CenterStageConstants.DEPO_FCLAW_OPEN),
                new ServoTestInfo(robot.depoTurn, CenterStageConstants.DEPO_TURN_INIT,
                        CenterStageConstants.DEPO_TURN_INIT),
        };

        int testCounter = 0;
        ETest currentTest = ETest.NONE;

        telemetry.addData("Waiting", "LinearTester");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            //choosing
            if (gamepad1.right_trigger > 0.9 && Button.BTN_NEXT.canPress(timeStamp)) {
                testCounter++;
                if (testCounter >= ETest.getNumberTests()) {
                    testCounter = 0;
                }
                currentTest = ETest.getTest(testCounter);
            } else if (gamepad1.left_trigger > 0.9 && Button.BTN_PREV.canPress(timeStamp)) {
                testCounter--;
                if (testCounter < 0) {
                    testCounter = ETest.getNumberTests() - 1;
                }
                currentTest = ETest.getTest(testCounter);
            }

            telemetry.addData("Test", currentTest);
            telemetry.addData("Select", "Next:RightTrigger Prev:LeftTrigger");
            telemetry.addData("Run", "Start");

            // test loop
            if (gamepad1.start && Button.BTN_START.canPress(timeStamp)) {
                switch (currentTest) {
                    case DRIVE:
                        driveTest();
                        break;
                    case SERVO:
                        servoTest(servoTestInfos);
                        break;
                    case SERVO_CALIBRATE:
                        servoCalibrate(robot.servos);
                        break;
                    case ENCODER:
                        encoderTest();
                        break;
                    case GYRO:
                        gyroTest();
                        break;
                    case LED:
                       ledTest();
                        break;
                    case SLIDE:
                        slideTest();
                        break;
                    case SWITCH:
                        switchTest();
                        break;
                    case SENSOR:
                        sensorTest();
                        break;
                    case VOLTAGE:
                        voltageTest();
                        break;
                    case CYCLE:
                        cycleTest();
                        break;
                    case SLIDECALIBRATE:
                        slideCalibrate();
                        break;
                    case IntakeSensor:
                        intakeSensorTimeTest();
                        break;
                    case AUTOMATED:
                        automatedTest();
                        break;
                    case DISTANCE:
                        DistanceTest();
                        break;
                    case NONE:
                    default:
                        break;
                }
            }
            telemetry.update();
            idle();
        }
    }

    private void driveTest()
            throws InterruptedException {
        float[][] p = new float[][]{
                {0.25f, 0.25f},
                {-0.25f, -0.25f},
                {0.25f, -0.25f},
                {-0.25f, 0.25f},
        };

        back:
        for (int i = 0; i < 4; i++) {
//            robot.driveLeftFront.motor.resetDeviceConfigurationForOpMode();
//            robot.driveLeftBack.motor.resetDeviceConfigurationForOpMode();
//            robot.driveRightFront.motor.resetDeviceConfigurationForOpMode();
//            robot.driveRightBack.motor.resetDeviceConfigurationForOpMode();

            long startTimestamp = System.currentTimeMillis();
            long timeStamp = startTimestamp;

            while (opModeIsActive() &&
                    timeStamp - startTimestamp < 5000) {
                robot.driveLeftFront.setPower(p[i][0]);
                robot.driveLeftBack.setPower(p[i][0]);
                robot.driveRightFront.setPower((p[i][1]));
                robot.driveRightBack.setPower((p[i][1]));

                telemetry.addData("Test", "Drive");
                telemetry.addData("Front",
                        "Left:" + integerFormatter.format(robot.driveLeftFront.getCurrentPosition()) +
                                " Right:" + integerFormatter.format(robot.driveRightFront.getCurrentPosition()));
                telemetry.addData("Back",
                        "Left:" + integerFormatter.format(robot.driveLeftBack.getCurrentPosition()) +
                                " Right:" + integerFormatter.format(robot.driveRightBack.getCurrentPosition()));
                telemetry.addData("Back", "LeftStick");

                if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                    break back;
                }

                telemetry.update();
                idle();
                timeStamp = System.currentTimeMillis();
            }

            //drive.stop();
        }

        robot.driveLeftFront.setPower(0);
        robot.driveLeftBack.setPower(0);
        robot.driveRightFront.setPower(0);
        robot.driveRightBack.setPower(0);
        robot.driveLeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveLeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveRightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveRightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        idle();
    }

    private void switchTest()
            throws InterruptedException {
        while (opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                break;
            }

            telemetry.addData("Test", "Switches");
            telemetry.addData(robot.slideSwitch.toString(), Boolean.toString(!robot.slideSwitch.isTouch()));
            telemetry.addData(robot.hSwitch.toString(), Boolean.toString(!robot.hSwitch.isTouch()));

            telemetry.addData("Back", "LeftStick");

            telemetry.update();
            idle();
        }
    }

    private void gyroTest() throws InterruptedException {

        ((I2cDeviceSynchDevice) robot.imu).resetDeviceConfigurationForOpMode();

        robot.driveLeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.driveLeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.driveRightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.driveRightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        float headingNavxBase = 0;
        float headingImuBase = 0;

        try {
            while (opModeIsActive()) {
                long timeStamp = System.currentTimeMillis();

                Orientation anglesImu = robot.imu.getRobotOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);

                float headingImu = AngleUnit.DEGREES.normalize(AngleUnit.DEGREES.fromUnit(anglesImu.angleUnit, anglesImu.firstAngle));

                if (gamepad1.start && Button.BTN_START.canPress(timeStamp)) {
                    headingImuBase = headingImu;
                    idle();
                } else if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                    break;
                }

                telemetry.addData("Test", "Gyro");
                telemetry.addData("Heading imu", String.format("%.3f", headingImu - headingImuBase));
                telemetry.addData("Reset", "Start");
                telemetry.addData("Back", "LeftStick");

                telemetry.update();
                idle();
            }
            idle();
        } catch (Exception e) {
            e.printStackTrace();
        }

        robot.driveLeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveLeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveRightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveRightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        idle();
    }

    private void servoTest(ServoTestInfo[] servoTestInfos) throws InterruptedException {
        while (opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            if (gamepad1.right_trigger > 0.9 && Button.BTN_NEXT.canPress(timeStamp)) {
                servoTestCounter++;
                if (servoTestCounter >= servoTestInfos.length) {
                    servoTestCounter = 0;
                }
            } else if (gamepad1.left_trigger > 0.9 && Button.BTN_PREV.canPress(timeStamp)) {
                servoTestCounter--;
                if (servoTestCounter < 0) {
                    servoTestCounter = servoTestInfos.length - 1;
                }
            } else if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                return;
            } else if (gamepad1.start && Button.BTN_START.canPress(timeStamp)) {
                servoTest(servoTestInfos[servoTestCounter]);
            }

            telemetry.addData("Select", "Next:RightTrigger Prev:LeftTrigger");
            telemetry.addData("Servo", servoTestInfos[servoTestCounter].servo);
            telemetry.addData("Run", "Start");
            telemetry.addData("Back", "LeftStick");

            telemetry.update();

            idle();
        }
    }

    private void servoTest(ServoTestInfo servoTestInfo)
            throws InterruptedException {
        for (int i = 0; i <= servoTestInfo.positions.length; i++) {
            float currentPosition = servoTestInfo.servo.getPosition();
            float position;
            if (i < servoTestInfo.positions.length) {
                position = servoTestInfo.positions[i];
            } else {
                position = servoTestInfo.servo.getInitialPosition();
            }

            long startTimestamp = System.currentTimeMillis();
            long timeStamp = startTimestamp;
            long timeout = (long) (Math.abs(position - currentPosition) * 1000 * servoTestInfo.timeScale);
            //test
            telemetry.addData("Position", Float.toString(servoTestInfo.servo.getPosition()));
            telemetry.addData("Servo", servoTestInfo.servo);
            //============
            while (opModeIsActive() &&
                    timeStamp - startTimestamp < timeout) {
                servoTestInfo.servo.setPosition(position);

                if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                    return;
                }

                telemetry.addData("Position", Float.toString(servoTestInfo.servo.getPosition()));
                telemetry.addData("Servo", servoTestInfo.servo);
                telemetry.addData("Back", "LeftStick");
                telemetry.update();
                idle();
                timeStamp = System.currentTimeMillis();
            }
        }
    }

    private void servoCalibrate(List<HwServo> servoCalibrateList)
            throws InterruptedException {
        int posJoy1 = (int) (servoCalibrateList.get(servoCalibrateCounter).getPosition() * 255f);

        while (opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            if (gamepad1.right_trigger > 0.9 && Button.BTN_NEXT.canPress(timeStamp)) {
                servoCalibrateCounter++;
                if (servoCalibrateCounter >= servoCalibrateList.size()) {
                    servoCalibrateCounter = 0;
                }
                posJoy1 = (int) (servoCalibrateList.get(servoCalibrateCounter).getPosition() * 255f);
            } else if (gamepad1.left_trigger > 0.9 && Button.BTN_PREV.canPress(timeStamp)) {
                servoCalibrateCounter--;
                if (servoCalibrateCounter < 0) {
                    servoCalibrateCounter = servoCalibrateList.size() - 1;
                }
                posJoy1 = (int) (servoCalibrateList.get(servoCalibrateCounter).getPosition() * 255f);
            }

            //calibration
            if (gamepad1.x && Button.BTN_MINUS.canPress4Short(timeStamp)) {
                posJoy1 -= MIN_SERVO_TICK;
            } else if (gamepad1.b && Button.BTN_PLUS.canPress4Short(timeStamp)) {
                posJoy1 += MIN_SERVO_TICK;
            } else if (gamepad1.y && Button.BTN_MAX.canPress(timeStamp)) {
                posJoy1 = 255;
            } else if (gamepad1.a && Button.BTN_MIN.canPress(timeStamp)) {
                posJoy1 = 0;
            }

            posJoy1 = Range.clip(posJoy1, 0, 255);
            servoCalibrateList.get(servoCalibrateCounter).setPosition(posJoy1 / 255f);

            if (gamepad1.right_bumper && Button.BTN_MIN.canPress(timeStamp)) {
                robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
            } else if (gamepad1.left_bumper && Button.BTN_MIN.canPress(timeStamp)) {
                robot.intake.setPower(-CenterStageConstants.POWER_SPINNER);
            } else if(gamepad1.dpad_left && Button.BTN_MIN.canPress(timeStamp)) {
                robot.intake.setPower(0f);
            }

            if (gamepad1.left_stick_y >= 0.5f) {
                robot.hslides.setTargetPosition(CenterStageConstants.AUTO_HSLIDES_OUT);
                robot.hslides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.hslides.setPower(1f);
            } else if (gamepad1.right_stick_y >= 0.5f) {
                robot.hslides.setTargetPosition(-80);
                robot.hslides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.hslides.setPower(1f);
            }

            if (gamepad1.dpad_down && BTN_dpad_down.canPress(timeStamp)) {
                robot.slides.setTargetPosition(CenterStageConstants.LEVELONE);
                robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.slides.setPower(1f);
            } else if (gamepad1.dpad_right && BTM_dpad_right.canPress(timeStamp)) {
                robot.slides.setTargetPosition(CenterStageConstants.LEVELTWO);
                robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.slides.setPower(1f);
            } else if (gamepad1.dpad_up && BTN_dpad_up.canPress(timeStamp)) {
                robot.slides.setTargetPosition(CenterStageConstants.LEVELTWO);
                robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.slides.setPower(1f);
            } else if (gamepad1.right_stick_button && Button.BTN_MIN.canPress(timeStamp)) {
                robot.slides.setTargetPosition(-30);
                robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.slides.setPower(1f);
            } else if (gamepad1.left_stick_button && Button.BTN_MIN.canPress(timeStamp)) {
                robot.slides.setTargetPosition(CenterStageConstants.AUTO_SLIDES);
                robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.slides.setPower(1f);
            }



            telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RightStick");
            telemetry.addData("Position", Integer.toString(posJoy1));
            telemetry.addData("Servo", servoCalibrateList.get(servoCalibrateCounter));
            telemetry.addData("Select", "Next: RightTrigger Prev: LeftTrigger");
            telemetry.addData("Back", "LeftStick");
            telemetry.addData("IntakeMethods TwoBar Voltage:", robot.intakeTwoBarAnalog.getVoltage());
            telemetry.addData("IntakeSensorVoltage:", robot.intakeSensor.getVoltage());
            telemetry.update();
            idle();
        }
    }

    private void encoderTest()
            throws InterruptedException {
        robot.driveLeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.driveLeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.driveRightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        robot.driveRightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        robot.slides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);


        int driveLeftFrontInitialPosition = robot.driveLeftFront.getCurrentPosition();
        int driveLeftBackInitialPosition = robot.driveLeftBack.getCurrentPosition();
        int driveRightFrontInitialPosition = robot.driveRightFront.getCurrentPosition();
        int driveRightBackInitialPosition = robot.driveRightBack.getCurrentPosition();

        while (opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            if (gamepad1.start && Button.BTN_START.canPress(timeStamp)) {

                driveLeftFrontInitialPosition = robot.driveLeftFront.getCurrentPosition();
                driveLeftBackInitialPosition = robot.driveLeftBack.getCurrentPosition();
                driveRightFrontInitialPosition = robot.driveRightFront.getCurrentPosition();
                driveRightBackInitialPosition = robot.driveRightBack.getCurrentPosition();

                robot.slides.resetPosition();

                idle();
            } else if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                break;
            }

            if (!robot.slideSwitch.isTouch()) {
                robot.slides.resetPosition();
            }

            telemetry.addData("Test", "Encoder");
            telemetry.addData("Front",
                    "Left:" + integerFormatter.format(robot.driveLeftFront.getCurrentPosition() - driveLeftFrontInitialPosition) +
                            " Right:" + integerFormatter.format(robot.driveRightFront.getCurrentPosition() - driveRightFrontInitialPosition));
            telemetry.addData("Back",
                    "Left:" + integerFormatter.format(robot.driveLeftBack.getCurrentPosition() - driveLeftBackInitialPosition) +
                            " Right:" + integerFormatter.format(robot.driveRightBack.getCurrentPosition() - driveRightBackInitialPosition));
            telemetry.addData(robot.slides.toString(), integerFormatter.format(robot.slides.getCurrentPosition()));
            telemetry.addData("Reset", "Start");
            telemetry.addData("Back", "LeftStick");
            telemetry.update();
            idle();
        }

        robot.driveLeftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveLeftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveRightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.driveRightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        idle();
    }

    private void endswitchTest()
            throws InterruptedException {
        while (opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                break;
            }

            telemetry.addData("Test", "Switches");
            telemetry.addData(robot.slideSwitch.toString(), Boolean.toString(robot.slideSwitch.isTouch()));
            telemetry.addData(robot.hSwitch.toString(), Boolean.toString(robot.hSwitch.isTouch()));

            telemetry.addData("Back", "LeftStick");

            telemetry.update();
            idle();
        }
    }

    private void slideTest()
            throws InterruptedException {
        final int TIME = 1500;
        float slidePower = -1f;

        // i = 1, slide down until touching the switch and reset the encoder
        // i = 2, slide up for 1 second and ignore the switch
        // i = 3, slide down until touching the switch and reset the encoder
        for (int i = 1; i <= 3; i++) {
            long startTime = System.currentTimeMillis();
            long timeStamp = startTime;
            while (opModeIsActive() && timeStamp - startTime < TIME) {
                robot.slides.setPower(slidePower);

                if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                    break;
                } else if (robot.slideSwitch.isTouch() && i != 2) {
                    robot.slides.resetPosition();
                    break;
                }
                telemetry.addData("Test", "Slide");
                telemetry.addData("Back", "LeftStick");
                telemetry.addData("Slide Position",
                        integerFormatter.format(robot.slides.getCurrentPosition()));
                telemetry.update();
                idle();
                timeStamp = System.currentTimeMillis();
            }
            slidePower = -slidePower;
        }

        robot.slides.setPower(0);
        idle();
    }

    private void sensorTest()
            throws InterruptedException {
        final double SCALE_FACTOR = 255;
        float cupColorHsvValues[] = {0F, 0F, 0F};
        float intakeColorHsvValues[] = {0F, 0F, 0F};
        
        double rightdistance = 0;

        while (opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();
            if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                break;
            }
            // convert the RGB values to HSV values.
            // multiply by the SCALE_FACTOR.
            // then cast it back to int (SCALE_FACTOR is a double)

            if (gamepad1.a && BTM_a.canPress(timeStamp)) {
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_MIDDLE);
            }
            
            if (robot.RightUltrasonicSensor.getVoltage() < 1.5) {
                rightdistance = robot.RightUltrasonicSensor.getVoltage();
            }

            telemetry.addData("Test", "Sensors");

           //0.347, 0.3385
            //(0.208,6),(0.2445,10)

//            telemetry.addData("Hue cupColor", integerFormatter.format(cupColorHsvValues[0]));
 //           telemetry.addData("Hue intakeColor", integerFormatter.format(intakeColorHsvValues[0]));
            telemetry.addData("IntakeMethods Sensor", robot.intakeSensor.getVoltage());
            telemetry.addData("Slides encoder", integerFormatter.format(robot.slides.getCurrentPosition()));
            telemetry.addData("hslides encoder", integerFormatter.format(robot.hslides.getCurrentPosition()));
            telemetry.addData("IntakeMethods TwoBar Voltage:", robot.intakeTwoBarAnalog.getVoltage());
//            telemetry.addData("BackUltrasonicSensor",robot.BackUltrasonicSensor.getVoltage());
            telemetry.addData("RightUltrasonicSensor",robot.RightUltrasonicSensor.getVoltage());

            if (!robot.slideSwitch.isTouch()) {
                robot.slides.resetPosition();
            }

            if (!robot.hSwitch.isTouch()) {
                robot.hslides.resetPosition();
            }

            telemetry.addData("Back", "LeftStick");

            telemetry.update();
            idle();
        }
    }

    private void voltageTest()
            throws InterruptedException {
        long timeStamp = System.currentTimeMillis();

        while (opModeIsActive()) {

            if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                break;
            }

            if (System.currentTimeMillis() - timeStamp < 2000) {
                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_COLLECT);
                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DOWN);
            }

            if (System.currentTimeMillis() - timeStamp >= 2000) {
                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
            }

            telemetry.addData("VoltageSensor", robot.intakeTwoBarAnalog.getVoltage());
            telemetry.update();
            idle();
        }
    }
    private void intakeSensorTimeTest() throws InterruptedException {

        int pixelsinrobot = 0;
        double intakesensorvoltage = 0;
        boolean firstpixelintake = true;
        boolean secondpixelintake = false;
        boolean onepixel = false;
        boolean firstvoltageshift = false;
        boolean secondvoltageshift = false;
        boolean thirdvoltageshift = false;
        boolean fourthvoltageshift = false;
        long timepixel1 = 0;
        long timepixel2 = 0;
        long timepixel3 = 0;
        long timepixel4 = 0;

        while (opModeIsActive()) {
            long timestamp = System.currentTimeMillis();

            if (gamepad1.b && BTN_b.canPress(timestamp)) {
                robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_COLLECT);
                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DOWN);
            }

            if (gamepad1.y && BTM_a.canPress(timestamp)) {
                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                robot.intake.setPower(0f);
            }

            if (gamepad1.x && BTN_X.canPress(timestamp)) {
                long timestamp1 = System.currentTimeMillis();
                robot.intake.setPower(1f);

                if (intakesensorvoltage < 1.75 && firstvoltageshift == false && firstpixelintake == true) {
                        timepixel4 = 0;
                        firstvoltageshift = true;
                        timepixel1 = System.currentTimeMillis();
                        secondvoltageshift = false;
                        thirdvoltageshift = false;
                        fourthvoltageshift = false;
                        firstpixelintake = false;
                    } else if (intakesensorvoltage > 1.75 && firstvoltageshift == true && secondvoltageshift == false) {
                        timepixel2 = System.currentTimeMillis();
                        secondvoltageshift = true;
                    } else if (intakesensorvoltage < 1.75 && firstvoltageshift == true && secondvoltageshift == true && thirdvoltageshift == false) {
                        timepixel3 = System.currentTimeMillis();
                        thirdvoltageshift = true;
                    } else if (intakesensorvoltage > 1.75 && firstvoltageshift == true && secondvoltageshift == true && thirdvoltageshift == true && fourthvoltageshift == false) {
                        timepixel4 = System.currentTimeMillis();
                        firstvoltageshift = false;
                        timepixel1 = 0;
                        timepixel2 = 0;
                        timepixel3 = 0;
                }
            }

            telemetry.addData("VoltageSensor", robot.intakeTwoBarAnalog.getVoltage());
            telemetry.addData("IntakeSensor", robot.intakeSensor.getVoltage());
            telemetry.addData("intakeSensorTimeUp", timepixel2 - timepixel1);
            telemetry.addData("intakeSensorTimeDown", timepixel3 - timepixel2);
            telemetry.addData("intakeSensorTimeUp2",timepixel4 - timepixel3);
            telemetry.update();
            idle();
        }
    }
    private void ledTest() throws InterruptedException {
        for (int i = 0; i <5; i++) {
            robot.leds[i].on();
            robot.leds[i].draw();
            sleep(800);
        }
        sleep(2000);
        for (int i = 0; i <5; i++) {
            sleep(300);
            robot.leds[i].off();
            robot.leds[i].draw();
        }
        telemetry.addLine("All LED tested");
        telemetry.update();
        idle();
    }

    private void cycleTest()
            throws InterruptedException {

        long timeStamp = System.currentTimeMillis();
        boolean intake = false;
        boolean transfer = false;
        boolean slides = false;
        boolean depo = false;

        while (opModeIsActive()) {

            if (gamepad1.left_stick_button && Button.BTN_BACK.canPress(timeStamp)) {
                break;
            }

            if (System.currentTimeMillis() - timeStamp < 3000 && intake == false) {
                intake = true;
                long timeStamp1 = System.currentTimeMillis();
                robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_COLLECT);
                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DOWN);
//              robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
                telemetry.addData("IntakeMethods Speed", System.currentTimeMillis() - timeStamp1);
            }

            if (System.currentTimeMillis() - timeStamp >= 3000 && System.currentTimeMillis() - timeStamp < 6000 && intake == true && transfer == false) {
                transfer = true;
                long timeStamp2 = System.currentTimeMillis();
                robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);

                if (robot.intakeTwoBarAnalog.getVoltage() >= 2.355f) {
                    robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
                    robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                    telemetry.addData("Transfer Speed",System.currentTimeMillis() - timeStamp2);
                }
            }

            if (System.currentTimeMillis() - timeStamp >= 9000 && System.currentTimeMillis() - timeStamp < 12000 && intake == true && transfer == true && slides == false) {
                slides = true;
                long timeStamp3 = System.currentTimeMillis();
                robot.slides.setTargetPosition(CenterStageConstants.LEVELTHREE);
                robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.slides.setPower(CenterStageConstants.POWER_SPINNER);
                telemetry.addData("Slide Speed",System.currentTimeMillis() - timeStamp3);
            }

            if (System.currentTimeMillis() - timeStamp >= 12000 && intake == true && transfer == true && slides == true && depo == false) {
                depo = true;
                long timeStamp4 = System.currentTimeMillis();
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
                telemetry.addData("Depo Speed",System.currentTimeMillis() - timeStamp4);
            }

            telemetry.update();
            idle();
        }
    }

    private void slideCalibrate()
            throws InterruptedException {

        int slideCalibrateCounter = 0;
        long timestamp = System.currentTimeMillis();
        boolean runslides = false;

        while (opModeIsActive()) {

            if (gamepad1.dpad_left && BTN_dpad_left.canPress(timestamp)) {
                runslides = false;
                slideCalibrateCounter = -30;
                runslides = true;
            }

            if (gamepad1.dpad_down && BTN_dpad_down.canPress(timestamp)) {
                runslides = false;
                slideCalibrateCounter = CenterStageConstants.LEVELONE;
                runslides = true;
            }

            if (gamepad1.dpad_right && BTM_dpad_right.canPress(timestamp)) {
                runslides = false;
                slideCalibrateCounter = CenterStageConstants.LEVELTWO;
                runslides = true;
            }

            if (gamepad1.dpad_up && BTN_dpad_up.canPress(timestamp)) {
                runslides = false;
                slideCalibrateCounter = CenterStageConstants.LEVELTHREE;
                runslides = true;
            }

            if (gamepad1.b && BTM_a.canPress(timestamp)) {
                runslides = false;
                slideCalibrateCounter = slideCalibrateCounter - 50;
                runslides = true;
            }

            if (gamepad1.x && BTN_X.canPress(timestamp)) {
                runslides = false;
                slideCalibrateCounter = slideCalibrateCounter + 50;
                runslides = true;
            }

            if (runslides = true) {
                slideCalibrateCounter = Range.clip(slideCalibrateCounter, -30, 2000);

                robot.slides.setTargetPosition(slideCalibrateCounter);
                robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.slides.setPower(1f);
            }

            telemetry.addData("Slide position",robot.slides.getCurrentPosition());
            telemetry.update();
            idle();
        }
    }
    private void automatedTest() throws InterruptedException {
        boolean firststep = false;
        boolean secondstep = false;
        boolean proceed = true;
        OpenCvCamera webcam;
        PipelineBlueSide blueSide;
        PipelineRedSide redSide;
        long timestamp = 0;
        long timestamp1 = 0;
        long timestamp2 = 0;
        long timestamp3 = 0;
        boolean done = false, update = true;
        while (opModeIsActive() && proceed) {
            if (firststep == false && !robot.slideSwitch.isTouch() && !robot.hSwitch.isTouch() && secondstep == false) {
                robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.slides.setTargetPosition(500);
                robot.slides.setPower(1f);
                robot.hslides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.hslides.setTargetPosition(500);
                robot.hslides.setPower(1f);
                firststep = true;
            }

            if (robot.slides.getCurrentPosition() > CenterStageConstants.MINIMUMSLIDE && firststep == true && secondstep == false) {
                timestamp = System.currentTimeMillis();
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_MIDDLE);
            }

            if (System.currentTimeMillis() - timestamp > 500) {
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
                robot.twoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_COLLECT);
            }

            if (robot.hSwitch.isTouch() && robot.slideSwitch.isTouch() && secondstep == false) {
                robot.hslides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.hslides.setTargetPosition(0);
                robot.hslides.setPower(1f);
                robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.slides.setTargetPosition(0);
                robot.slides.setPower(1f);
            }

            if (!robot.hSwitch.isTouch() && firststep == true && !robot.slideSwitch.isTouch() && secondstep == false) {
                robot.slides.setPower(0f);
                robot.hslides.setPower(0f);
                telemetry.addData("hswitch","passed");
                telemetry.addData("hslides","passed");
                telemetry.addData("vslideswitch","passed");
                telemetry.addData("vslides","passed");
                secondstep = true;
            }

             if (secondstep) {
                 timestamp = System.currentTimeMillis();
                 robot.intake.setPower(1f);
             }

             if (System.currentTimeMillis() - timestamp > 500 && System.currentTimeMillis() - timestamp < 1000) {
                 robot.intake.setPower(-1f);
             }

             if (System.currentTimeMillis() - timestamp > 1000 && System.currentTimeMillis() - timestamp < 1200) {
                 robot.intake.setPower(0f);
                 telemetry.addData("intake motor","passed");
             }

             if (System.currentTimeMillis() - timestamp > 1200 && System.currentTimeMillis() - timestamp < 2000) {
                 robot.hang.setPosition(CenterStageConstants.HANGUP);
                 robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_COLLECT);
                 robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DOWN);
                 robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
                 robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
                 robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
                 robot.droneLauncher.setPosition(CenterStageConstants.DRONE_LAUNCH);
                 robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLELEFTOUT);
            }

             if (System.currentTimeMillis() - timestamp > 2000 && System.currentTimeMillis() - timestamp < 2300) {
                 robot.hang.setPosition(CenterStageConstants.HANGDOWN);
                 robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);
                 robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
                 robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
                 robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
                 robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
                 robot.droneLauncher.setPosition(CenterStageConstants.DRONE_REST);
                 robot.purplePixelDropper.setPosition(CenterStageConstants.PURPLELEFTIN);
             }

             if (secondstep == true && robot.intakeTilt.getPosition() == CenterStageConstants.INTAKE_TILT_UP && robot.intakeTwoBarAnalog.getVoltage() > CenterStageConstants.MINIMUM_INTAKE_TWOBAR_VOLTAGE) {
                 robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DOWN);
                 telemetry.addData("servos","passed");
                 telemetry.addData("voltage sensor","passed");
                 timestamp1 = System.currentTimeMillis();
             }

             if (System.currentTimeMillis() - timestamp1 > 300 && System.currentTimeMillis() - timestamp1 < 1500) {
                 for (int i = 0; i <5; i++) {
                     robot.leds[i].on();
                     robot.leds[i].draw();
                     sleep(500);
                 }
                 sleep(500);
                 for (int i = 0; i <5; i++) {
                     sleep(300);
                     robot.leds[i].off();
                     robot.leds[i].draw();
                 }
                 telemetry.addLine("All LED tested");
                 telemetry.update();
                 idle();

                 telemetry.addData("LEDs","passed");
                 telemetry.addData("All Tests","Completed");
                 proceed = false;
                 done = true;
             }

             if (done == true && proceed == false && update == true) {
                 telemetry.addData("time", System.currentTimeMillis());
                 update = false;
             }

             telemetry.update();
             idle();
        }
    }
    private void DistanceTest() throws InterruptedException {

        while (opModeIsActive()) {
            robot.RightUltrasonicSensor.getVoltage();
//            robot.BackUltrasonicSensor.getVoltage();
        }
    }
}