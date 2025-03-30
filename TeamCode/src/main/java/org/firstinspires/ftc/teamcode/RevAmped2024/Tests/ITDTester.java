package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.pedropathing.localization.PoseUpdater;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.RobotRevampedITD;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import java.text.DecimalFormat;
import java.util.List;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;
import revAmped.config.CenterStageConstants;

@Disabled
@TeleOp(name = "IntoTheDeepTester", group = "Test")
public class ITDTester extends LinearOpMode {
    private RobotRevampedITD robot;

    private final static float MIN_SERVO_TICK = 1;
    private final static DecimalFormat integerFormatter = new DecimalFormat("######");

    private final static DecimalFormat decimalFormatter = new DecimalFormat("###.##");

    private ServoTestInfo[] servoTestInfos;

    private int servoCalibrateCounter = 0;
    private int servoTestCounter = 0;

    private Button x = new Button();
    private Button y = new Button();
    private Button a = new Button();
    private Button b = new Button();
    private Button right_stick = new Button();
    private Button right_trigger = new Button();
    private Button left_trigger = new Button();

    public static int posJoy1 = 0;

    public enum ETest {
        VOLTAGE_SENSOR,
        NONE,
        SERVO,
        SERVO_CALIBRATE,
        DRIVE,
        LOCALIZATION,
        SLIDE,
        SENSOR;


        private static int numberTests = 0;

        public static ITDTester.ETest getTest(int ordinal) {
            for (ITDTester.ETest e : values()) {
                if (e.ordinal() == ordinal) {
                    return e;
                }
            }

            return NONE;
        }

        public static int getNumberTests() {
            if (numberTests == 0) {
                for (ITDTester.ETest e : values()) {
                    numberTests++;
                }
            }
            return numberTests;
        }
    }

    private RevAmpedGamepad gamepad_1;
    private RevAmpedGamepad gamepad_2;

    private int servospeed = 1;

    @Override
    public void runOpMode() throws InterruptedException {
        robot = new RobotRevampedITD(this, RobotRevampedITD.OpModeType.TELEOP);
        gamepad_1 = new RevAmpedGamepad(gamepad1);
        gamepad_2 = new RevAmpedGamepad(gamepad2);

        servoTestInfos = new ServoTestInfo[]{

                new ServoTestInfo(robot.intakeArm, ITDConstants.INTAKE_ARM_COLLECT,
                        ITDConstants.INTAKE_ARM_UP),

                new ServoTestInfo(robot.intakeTrapdoor, ITDConstants.INTAKE_TRAPDOOR_OPEN,
                        ITDConstants.INTAKE_TRAPDOOR_CLOSED),

                new ServoTestInfo(robot.depoClaw, ITDConstants.DEPO_CLAW_CLOSED,
                        ITDConstants.DEPO_CLAW_OPEN),

                new ServoTestInfo(robot.depoArm, ITDConstants.DEPO_ARM_HIGH_BASKET,
                        ITDConstants.DEPO_ARM_TRANSFER,
                        ITDConstants.DEPO_ARM_HIGH_RUNG,
                        ITDConstants.DEPO_ARM_TRANSFER),

                new ServoTestInfo(robot.depoTilt, ITDConstants.DEPO_TILT_HIGH_BASKET,
                        ITDConstants.DEPO_TILT_LOW_BASKET,
                        ITDConstants.DEPO_TILT_TRANSFER),

                new ServoTestInfo(robot.depoWrist, ITDConstants.DEPO_WRIST_BASKET,
                        ITDConstants.DEPO_WRIST_RUNG,
                        ITDConstants.DEPO_WRIST_TRANSFER),

                new ServoTestInfo(robot.VHSlide, ITDConstants.VH_MGN_SPECIMEN_DEPO,
                        ITDConstants.VH_MGN_TRANSFER),

                new ServoTestInfo(robot.depoTurret, ITDConstants.DEPO_TURRET_AUTO_BASKET_SCORE,
                        ITDConstants.DEPO_TURRET_NEUTRAL),

                new ServoTestInfo(robot.intakeTilt, ITDConstants.INTAKE_TILT_UP,
                        ITDConstants.INTAKE_TILT_COLLECT),

                new ServoTestInfo(robot.ptoServo, ITDConstants.PTO_INACTIVE,
                        ITDConstants.PTO_ACTIVE)
        };

        int testCounter = 0;
        ETest currentTest = ETest.NONE;

        telemetry.addData("Waiting", "LinearTester");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            gamepad_1.update();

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
            if (gamepad_1.start.isPress()) {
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
                    case LOCALIZATION:
                        localizationTest();
                        break;
                    case SLIDE:
                        slideTest();
                        break;
                    case SENSOR:
                        sensorTest();
                        break;
                    case VOLTAGE_SENSOR:
                        VoltageTest();
                    case NONE:
                    default:
                        break;
                }
            }
            telemetry.update();
            idle();
        }
    }

    private void VoltageTest(){
        double voltage = robot.depoArm.getVoltage();
        telemetry.addData("Voltage",voltage);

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

            while (opModeIsActive() && timeStamp - startTimestamp < 5000) {
                gamepad_1.update();
                gamepad_2.update();

                robot.drive.leftFront.setPower(p[i][0]);
                robot.drive.leftRear.setPower(p[i][0]);
                robot.drive.rightFront.setPower((p[i][1]));
                robot.drive.rightRear.setPower((p[i][1]));

                telemetry.addData("Test", "Drive");
                telemetry.addData("Front",
                        "Left:" + integerFormatter.format(robot.drive.leftFront.getCurrentPosition()) +
                                " Right:" + integerFormatter.format(robot.drive.rightFront.getCurrentPosition()));
                telemetry.addData("Back",
                        "Left:" + integerFormatter.format(robot.drive.leftRear.getCurrentPosition()) +
                                " Right:" + integerFormatter.format(robot.drive.rightRear.getCurrentPosition()));
                telemetry.addData("Back", "LeftStick");

                if (gamepad_1.left_stick_button.isPress()) {
                    break back;
                }

                telemetry.update();
                idle();
                timeStamp = System.currentTimeMillis();
            }

            //drive.stop();
        }

        robot.drive.setPowers(0,0,0,0);
        robot.drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        idle();
    }

    private void servoCalibrate(List<HwServo2> servoCalibrateList)
            throws InterruptedException {

        posJoy1 = (int) (servoCalibrateList.get(servoCalibrateCounter).getPosition() * 255f);

        long timestamp = System.currentTimeMillis();

        while (opModeIsActive()) {
            robot.update();
            gamepad_1.update();

            timestamp = System.currentTimeMillis();

            if (gamepad1.right_trigger > 0.9 && right_trigger.canPress(timestamp)) {
                servoCalibrateCounter++;
                if (servoCalibrateCounter >= servoCalibrateList.size()) {
                    servoCalibrateCounter = 0;
                }
                posJoy1 = (int) (servoCalibrateList.get(servoCalibrateCounter).getPosition() * 255f);
            } else if (gamepad1.left_trigger > 0.9  && left_trigger.canPress(timestamp)) {
                servoCalibrateCounter--;
                if (servoCalibrateCounter < 0) {
                    servoCalibrateCounter = servoCalibrateList.size() - 1;
                }
                posJoy1 = (int) (servoCalibrateList.get(servoCalibrateCounter).getPosition() * 255f);
            }

            //calibration
            if (gamepad1.x && x.canPress(timestamp)) {
                posJoy1 -= servospeed;
            } else if (gamepad1.b && b.canPress(timestamp)) {
                posJoy1 += servospeed;
            } else if (gamepad1.y && y.canPress(timestamp)) {
                posJoy1 = 255;
            } else if (gamepad1.a && a.canPress(timestamp)) {
                posJoy1 = 0;
            }

            if (gamepad_1.dpad_up.isPress()) {
                servospeed += 5;
                servospeed = Range.clip(servospeed, 1, 100);
            }

            if (gamepad_1.dpad_down.isPress()) {
                servospeed -= 5;
                servospeed = Range.clip(servospeed, 1, 100);
            }

            posJoy1 = Range.clip(posJoy1, 0, 255);

            if (gamepad_1.right_bumper.isPress()) {
                robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
            } else if (gamepad_1.left_bumper.isPress()) {
                robot.intake.setPower(-CenterStageConstants.POWER_SPINNER);
            } else if(gamepad_1.dpad_left.isPress()) {
                robot.intake.setPower(0f);
            }

            telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RightStick");
            telemetry.addData("Position", Integer.toString(posJoy1));
            telemetry.addData("Servo", servoCalibrateList.get(servoCalibrateCounter));
            telemetry.addData("Select", "Next: RightTrigger Prev: LeftTrigger");
            telemetry.addData("Back", "LeftStick");
            telemetry.addData("speed",servospeed);
            telemetry.update();
            idle();
        }
    }

    private void servoTest(ServoTestInfo[] servoTestInfos) throws InterruptedException {
        while (opModeIsActive()) {
            gamepad_1.update();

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
            } else if (gamepad_1.left_stick_button.isPress()) {
                return;
            } else if (gamepad1.start) {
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
                gamepad_1.update();

                if (gamepad_1.left_stick_button.isPress()) {
                    break;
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

    private void sensorTest() throws InterruptedException {
        while (opModeIsActive()) {
            robot.update();
            gamepad_1.update();

            if (gamepad_1.left_stick_button.isPress()) {
                break;
            }

            robot.colorSensor.update();


            telemetry.addData("Back", "LeftStick");
            telemetry.addData("colorSensor",robot.colorSensor.detectionColorToString());
            telemetry.update();
        }
    }

    private void slideTest() throws InterruptedException {
        robot.vslides.resetPosition();

        while (opModeIsActive()) {
            robot.update();
            gamepad_1.update();

            robot.intakeTrapdoor.passThrough();

            if (gamepad_1.left_stick_button.isPress()) {
                break;
            }

            if (gamepad_1.dpad_up.isPress()) {
                robot.vslides.runToPosition(ITDConstants.VSLIDE_LOW_BASKET);
            }

            if (gamepad_1.dpad_right.isPress()) {
                robot.hslides.runToPosition(ITDConstants.HSLIDES_MAX);
            }

            if (gamepad_1.dpad_down.isPress()) {
                robot.vslides.retract();
            }

            if (gamepad_1.dpad_left.isPress()) {
                robot.hslides.retract();
            }

            telemetry.addData("hslides encoder", integerFormatter.format(robot.hslides.getCurrentPosition()));
            telemetry.addData("hswitch",robot.hSwitch.isTouch());
            telemetry.addData("vslides bottom encoder",integerFormatter.format(robot.vslides.leftMotor.getCurrentPosition()));
            telemetry.addData("vslides top encoder",integerFormatter.format(robot.vslides.rightMotor.getCurrentPosition()));
            telemetry.addData("vswitch",robot.vSwitch.isTouch());

            if (robot.hSwitch.isTouch()) {
                robot.hslides.resetPosition();
                robot.hslides.stop();
            }

            if (robot.vSwitch.isTouch()) {
                robot.vslides.stop();
                robot.vslides.resetPosition();
            }

            telemetry.addData("Back", "LeftStick");
            telemetry.update();
        }
    }

    private void localizationTest() throws InterruptedException {
        PoseUpdater poseUpdater = new PoseUpdater(hardwareMap);
        gamepad_1.update();

        while (opModeIsActive()) {
            poseUpdater.update();

            if (gamepad_1.left_stick_button.isPress()) {
                break;
            }

            telemetry.addData("Back", "LeftStick");
            telemetry.addData("Instructions","Moving the robot left should increase the y and moving the robot forward should increase the x.");
            telemetry.addData("Note","Make sure the pinpoint has a green light before starting.");
            telemetry.addData("x", poseUpdater.getPose().getX());
            telemetry.addData("y", poseUpdater.getPose().getY());
            telemetry.addData("heading", poseUpdater.getPose().getHeading());
            telemetry.update();
        }
    }
}
