package org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.Centerstage;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.roadrunner.drive.SampleMecanumDrive;

import revAmped.components.Button;
import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "CS TeleOp", group = "Game")
public class CSTeleOp extends OpMode {

    private RobotRevAmpedCS robot;
    private SampleMecanumDrive drive;

    //buttons
    private Button SLOW_MODE = new Button();
    private Button STACKTOP = new Button();
    private Button SLIDESOUT = new Button();
    private Button INTAKE_F = new Button();
    private Button INTAKE_R = new Button();
    private Button INTAKE_THREE = new Button();
    private Button GO_DOWN = new Button();
    private Button GO_UP = new Button();
    private Button GO_OUT = new Button();
    private Button LEVEL_ONE = new Button();
    private Button LEVEL_TWO = new Button();
    private Button LEVEL_THREE = new Button();
    private Button TRANSFER = new Button();
    private Button TILT_SERVO_DEPO = new Button();
    private Button drone = new Button();
    private Button hang = new Button();
    private Button Hslidesout = new Button();
    private Button Hslidesin = new Button();
    private Button Fix_Pixels = new Button();
    public enum IntakeState {
        FORWARD,
        REVERSE,
        STOP
    }

    public static IntakeState currentIntake = IntakeState.STOP;

    public enum TiltState {
        COLLECT,
        IN,
        UP,
        UNDER_BRIDGE,
        STACK5AND4
    }

    public static TiltState currentTilt = TiltState.UP;

    public enum IntakeTwoBarState {
        COLLECT,
        IN,
        MIDDLE,
        STACK5AND4
    }

    public static IntakeTwoBarState currentIntakeTwoBar = IntakeTwoBarState.IN;

    public enum IntakeDoorState {
        CLOSE,
        OPEN
    }

    public static IntakeDoorState currentIntakeDoor = IntakeDoorState.CLOSE;

    private enum depoFCLAW {
        CLOSE,
        OPEN
    }
    private depoFCLAW currentdepoFCLAW = depoFCLAW.OPEN;
    private enum depoBCLAW {
        CLOSE,
        OPEN
    }
    private depoBCLAW currentdepoBClaw = depoBCLAW.OPEN;
    public enum TwoBarState {
        DEPO,
        COLLECT,
        FIX
    }
    public static TwoBarState currentTwoBar = TwoBarState.COLLECT;

    public enum Slides {
        ONE,
        TWO,
        THREE,
        INIT,
        REALINIT
    }

    public static Slides slides = Slides.REALINIT;
    long TransferTimestamp, newTime;
    private final float DZ = 0.15f;
    float SLOW_MULT = 0.5f;
    private final float DZReset = 0.02f;
    int INIT = 0;
    int slideCnt = 0;
    boolean slowMode = false;
    private float lf = 0;
    private float lb = 0;
    private float rf = 0;
    private float rb = 0;
    int cnt = 0;

    long waitForSlides = 0;
    boolean timebreak = false;

    public enum Transfer {
        TRANSFERON,
        TRANSFEROFF
    }

    public Transfer currentTransfer = Transfer.TRANSFEROFF;

    public enum Drone {
        DRONEREST,
        DRONELAUNCH
    }

    public Drone currentDrone = Drone.DRONEREST;

    public enum Hang {
        HANGDOWN,
        HANGUP
    }
    public boolean slidesdown = false;
    public boolean slidesdownmanual = false;
    int currentslidepos = 0;
    public Hang currentHang = Hang.HANGDOWN;

    private long timestampintakeup;
    private boolean updatetimestampintakeup;
    private boolean updatetimestampintakedown;
    private long timestampintake, waitForIntakeMiddle;
    private boolean updateslideCnt;
    private boolean updatevoltage;
    private boolean updateintakeforward;
    private boolean overridebridge = false;
    private long timestampoverridebridge;
    private int hslidepos;

    private float hslideavg;

    private enum CycleState{
        Init,
        Intake,
        Transfer,
        Depo;
    }
    private CycleState currentCycleState = CycleState.Init;

    private enum Hslides {
        INIT,
        RUNTOINIT,
        PRESET;
    }

    private Hslides currentHslides = Hslides.INIT;

    private int hslidecnt = 0;

    private boolean bringintakedownhslides = true;

    private long transferhslidesback;
    private boolean updatetransferhslidesback;
    private enum depoTurn {
        INIT,
        LEFT,
        MIDDLE,
        RIGHT;
    }
    private depoTurn currentDepoTurn = depoTurn.INIT;
    private long clawcloseslidedelay = 0;
    private boolean doorsclosed = false;
    private boolean extremedepoturn = false;
    private Button ninetydegturn = new Button();
    static SensorThreadCS sensorThreadCS;
    LEDThreadCS ledThreadCS;
    public int pixelsinrobot = 0;
    private double intakesensorvoltage = 0;
    private boolean firstpixelintake = false;
    private boolean secondpixelintake = false;
    private boolean bringtwobarout = true;
    long timestamp1 = 0;
    long timestamp2 = 0;
    long intakereversethree = 0;
    private boolean intakewasforward = false;
    private boolean intakewasoff = false;
    private boolean runonce = true;
    private boolean runtwice = true;
    private boolean doaction = false;
    double x,y,rx;
    boolean intakestop = false;
    boolean dontbringtiltup = false;
    boolean firstcycle = true;
    @Override
    public void init() {

        robot = new RobotRevAmpedCS(this);
        robot.setBulkReadManual();

        sensorThreadCS = new SensorThreadCS(robot);
        Thread sensor = new Thread(sensorThreadCS);

        sensor.start();

        ledThreadCS = new LEDThreadCS(robot);
        Thread LED = new Thread(ledThreadCS);

        LED.start();

        drive = new SampleMecanumDrive(hardwareMap);

        gamepad1.reset();
        gamepad2.reset();

        currentIntakeTwoBar = IntakeTwoBarState.IN;
        currentIntakeDoor = IntakeDoorState.CLOSE;
        currentTilt = TiltState.IN;
        robot.hslides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (!robot.slideSwitch.isTouch()) {
            slides = Slides.INIT;
        } else {
            slides = Slides.REALINIT;
        }

        for (int i = 0; i < 5; i++) {
            robot.leds[i].off();
            robot.leds[i].draw();
        }
    }
    public void SlidesInit() {
        bringtwobarout = true;
        extremedepoturn = false;
        INIT = 0;
        slideCnt = 0;
        currentslidepos = 0;
        robot.slides.resetPosition();
        slidesdown = false;
        slidesdownmanual = false;
        robot.slides.setPower(0f);
    }

    public void SlidesOne() {
        slidesdown = false;
        int slidePos = CenterStageConstants.LEVELONE + slideCnt;
        Range.clip(slidePos, -10, CenterStageConstants.LEVELTHREE);
        robot.slides.setTargetPosition(slidePos);
        currentIntakeDoor = IntakeDoorState.OPEN;
        robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        if (doorsclosed) {
            if ((System.currentTimeMillis() - clawcloseslidedelay) > 200) {
                robot.slides.setPower(1f);
                doorsclosed = false;
            }
        } else {
            robot.slides.setPower(1f);
        }
    }

    public void SlidesTwo() {
        slidesdown = false;
        int slidePos = CenterStageConstants.LEVELTWO + slideCnt;
        Range.clip(slidePos, -10, CenterStageConstants.LEVELTHREE);
        robot.slides.setTargetPosition(slidePos);
        currentIntakeDoor = IntakeDoorState.OPEN;
        robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        if (doorsclosed == true) {
            if ((System.currentTimeMillis() - clawcloseslidedelay) > 200) {
                robot.slides.setPower(1f);
                doorsclosed = false;
            }
        } else {
            robot.slides.setPower(1f);
        }
    }

    public void SlidesThree() {
        slidesdown = false;
        int slidePos = CenterStageConstants.LEVELFOUR + slideCnt;
        Range.clip(slidePos, -10, CenterStageConstants.LEVELTHREE);
        robot.slides.setTargetPosition(slidePos);
        currentIntakeDoor = IntakeDoorState.OPEN;
        robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        if (doorsclosed == true) {
            if ((System.currentTimeMillis() - clawcloseslidedelay) > 200) {
                robot.slides.setPower(1f);
                doorsclosed = false;
            }
        } else {
            robot.slides.setPower(1f);
        }
    }
    public void SlidesRealInit() {
        CloseDepoClaws();
        robot.slides.setTargetPosition(robot.slides.getCurrentPosition()+250);
        robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.slides.setPower(1f);
        timestamp1 = System.currentTimeMillis();
    }
    public void SlidesRealInitContinued() {
        currentDepoTurn = depoTurn.INIT;
        currentTwoBar = TwoBarState.COLLECT;
    }
    public void SlidesRunToInit (){
        robot.slides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.slides.setPower(-1f);
        slides = Slides.INIT;
    }
    public void HslidesRunToInit() {
        hslidepos = 0;
        hslidecnt = 0;
        hslideavg = 0;
        robot.hslides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.hslides.setPower(-1f);
        if (!robot.hSwitch.isTouch() && currentTilt == TiltState.UP) {
            currentTilt = TiltState.IN;
            currentHslides = Hslides.INIT;
        }
    }

    public void HslidesInit() {
        if (robot.hSwitch.isTouch()){
                robot.hslides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                robot.hslides.setPower(-1f);
        } else {
                robot.hslides.setPower(0f);
                robot.hslides.resetPosition();
                hslidepos = 0;
                hslidecnt = 0;
                hslideavg = 0;
                bringintakedownhslides = true;
                dontbringtiltup = false;
        }
    }
    public void HslidesPreset() {
        hslidecnt = 0;
        if (hslidepos == 1) {
            robot.hslides.setTargetPosition(CenterStageConstants.TELEOP_HSLIDES_OUT);
        } else if (hslidepos == 2) {
            robot.hslides.setTargetPosition(CenterStageConstants.TELEOP_HSLIDES_MAX);
        }
        robot.hslides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        robot.hslides.setPower(1f);
    }

    public void SlidesRunToOne() {
        if (currentdepoFCLAW == depoFCLAW.OPEN || currentdepoBClaw == depoBCLAW.OPEN) {
            CloseDepoClaws();
            clawcloseslidedelay = System.currentTimeMillis();
            doorsclosed = true;
        }
        slideCnt = 0;
        slides = Slides.ONE;
    }
    public void SlidesRunToTwo() {
        if (currentdepoFCLAW == depoFCLAW.OPEN || currentdepoBClaw == depoBCLAW.OPEN) {
            CloseDepoClaws();
            clawcloseslidedelay = System.currentTimeMillis();
            doorsclosed = true;
        }
        slideCnt = 0;
        slides = Slides.TWO;
    }
    public void SlidesRunToThree() {
        if (currentdepoFCLAW == depoFCLAW.OPEN || currentdepoBClaw == depoBCLAW.OPEN) {
            CloseDepoClaws();
            clawcloseslidedelay = System.currentTimeMillis();
            doorsclosed = true;
        }
        slideCnt = 0;
        slides = Slides.THREE;
    }

    public void OpenDepoClaws() {
        currentdepoFCLAW = depoFCLAW.OPEN;
        currentdepoBClaw = depoBCLAW.OPEN;
    }

    public void CloseDepoClaws() {
        currentdepoFCLAW = depoFCLAW.CLOSE;
        currentdepoBClaw = depoBCLAW.CLOSE;
    }
    @Override
    public void loop() {

        long timestamp = System.currentTimeMillis();
        // must clear bulk cache for BulkCachingMode.MANUAL
        robot.clearBulkCache();

        /*
        led 0 = blue //one pixel
        led 1 = green //two pixels
        led 2 = red
        led 3 = white
        led 4 = yellow
         */

        // is reversed by default

        if (gamepad1.right_bumper && SLOW_MODE.canPress(timestamp)) {
            slowMode = !slowMode;
        }

        if (Math.abs(gamepad1.left_stick_y) > DZ) {
            y = -0.5*Math.tan(gamepad1.left_stick_y*1.12); // Remember, this is reversed!
        } else {
            y = 0;
        }

        if (Math.abs(gamepad1.left_stick_x) > DZ) {
            x = 0.5*Math.tan(gamepad1.left_stick_x*1.12);
        } else {
            x = 0;
        }

        if (Math.abs(gamepad1.right_stick_x) > DZ) {
            rx = 0.5*Math.tan(gamepad1.right_stick_x*1.12);
        } else {
            rx = 0;
        }

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double frontLeftPow = (y + x + rx) / denominator;
        double backLeftPow = (y - x + rx) / denominator;
        double frontRightPow = (y - x - rx) / denominator;
        double backRightPow = (y + x - rx) / denominator;

        robot.driveLeftFront.setPower(slowMode ? SLOW_MULT * frontLeftPow : frontLeftPow);
        robot.driveLeftBack.setPower(slowMode ? SLOW_MULT * backLeftPow : backLeftPow);
        robot.driveRightFront.setPower(slowMode ? SLOW_MULT * frontRightPow : frontRightPow);
        robot.driveRightBack.setPower(slowMode ? SLOW_MULT * backRightPow : backRightPow);

        if (gamepad2.right_bumper && INTAKE_F.canPress(timestamp)) {
            intakereversethree = System.currentTimeMillis();

            if (currentIntake == IntakeState.FORWARD) {
                intakewasforward = true;
                intakewasoff = false;
                doaction = false;
                if (intakestop == true) {
                    currentIntake = IntakeState.STOP;
                } else {
                    currentIntake = IntakeState.REVERSE;
                }
            } else {
                intakewasoff = true;
                intakewasforward = false;
                doaction = false;
                currentIntake = IntakeState.FORWARD;
            }
        } else if (gamepad2.left_bumper && INTAKE_R.canPress(timestamp)) {
            //toggle between stop and reverse
            doaction = true;
            if (currentIntake == IntakeState.REVERSE) {
                if (intakewasforward == true) {
                    currentIntake = IntakeState.FORWARD;
                    intakewasoff = false;
                    intakewasforward = false;
                } else {
                    currentIntake = IntakeState.STOP;
                    intakewasoff = false;
                    intakewasforward = false;
                }
            } else if (currentIntake == IntakeState.STOP) {
                currentIntake = IntakeState.REVERSE;
                intakewasoff = true;
                intakewasforward = false;
            } else if (currentIntake == IntakeState.FORWARD) {
                currentIntake = IntakeState.REVERSE;
                intakewasoff = false;
                intakewasforward = true;
            }
        } else if (gamepad2.left_stick_button && INTAKE_THREE.canPress(timestamp)) {
            currentIntake = IntakeState.STOP;
        } else if (System.currentTimeMillis() - intakereversethree < 500) {
            currentIntake = IntakeState.REVERSE;
            doaction = true;
        } else if (intakewasforward == true && doaction == true) {
            currentIntake = IntakeState.FORWARD;
            intakewasforward = false;
            intakewasoff = false;
            doaction = false;
        } else if (doaction == true) {
            currentIntake = IntakeState.STOP;
            intakewasforward = false;
            intakewasoff = false;
            doaction = false;
        }

        //based on intake state, set power to intake motor
        if (currentIntake == IntakeState.FORWARD) {
            robot.intake.setPower(CenterStageConstants.POWER_SPINNER);
        } else if (currentIntake == IntakeState.REVERSE) {
            robot.intake.setPower(-CenterStageConstants.POWER_SPINNER);
        } else {
            robot.intake.setPower(0f);
        }

        if (gamepad2.b && GO_DOWN.canPress(timestamp)) {
            if (slides == Slides.INIT && currentHslides == Hslides.INIT) {
                if ((currentTilt == TiltState.UNDER_BRIDGE || currentTilt == TiltState.UP) && overridebridge == false) {
                overridebridge = true;
                currentTilt = TiltState.IN;
                timestampoverridebridge = System.currentTimeMillis();
                }

                else {
                OpenDepoClaws();
                currentIntakeDoor = IntakeDoorState.CLOSE;
                currentIntakeTwoBar = IntakeTwoBarState.MIDDLE;
                waitForIntakeMiddle = System.currentTimeMillis();
                updatetimestampintakedown = true;
                updateintakeforward = true;
                }
            }

            else if (currentTwoBar == TwoBarState.DEPO) {
                currentdepoFCLAW = depoFCLAW.OPEN;
            }
        }

        if (overridebridge == true && System.currentTimeMillis() - timestampoverridebridge > 300) {
            overridebridge = false;
            OpenDepoClaws();
            currentIntakeDoor = IntakeDoorState.CLOSE;
            currentIntakeTwoBar = IntakeTwoBarState.MIDDLE;
            waitForIntakeMiddle = System.currentTimeMillis();
            updatetimestampintakedown = true;
            updateintakeforward = true;
        }


        if (currentIntakeTwoBar == IntakeTwoBarState.MIDDLE && (System.currentTimeMillis() - waitForIntakeMiddle > 150) && updatetimestampintakedown == true) {
            currentTilt = TiltState.COLLECT;
            timestampintake = System.currentTimeMillis();
            updatetimestampintakedown = false;
        }

        if (gamepad2.y && GO_UP.canPress(timestamp)) {
            if (slides != Slides.INIT && currentTwoBar == TwoBarState.DEPO) {
                slides = Slides.INIT;
                INIT = -30;
                currentIntakeDoor = IntakeDoorState.OPEN;
                slideCnt = 550;

                int slidePos = robot.slides.getCurrentPosition() + slideCnt;

                if (slidePos > CenterStageConstants.LEVELTHREE) {
                    slidePos = CenterStageConstants.LEVELTHREE;
                }

                currentslidepos = slidePos;
                robot.slides.setTargetPosition(slidePos);
                robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                robot.slides.setPower(1f);
                waitForSlides = System.currentTimeMillis();
                slidesdownmanual = true;

            } else if (slides != Slides.INIT && currentTwoBar == TwoBarState.FIX) {
                slides = Slides.INIT;
                INIT = -30;
                currentIntakeDoor = IntakeDoorState.OPEN;
                currentTwoBar = TwoBarState.COLLECT;
                slideCnt = 0;
                waitForSlides = System.currentTimeMillis();
                slidesdown = true;
            }

            else if (currentIntakeTwoBar == IntakeTwoBarState.COLLECT || currentIntakeTwoBar == IntakeTwoBarState.STACK5AND4) {
                if (currentHslides != Hslides.INIT) {
                    bringintakedownhslides = false;
                    updatetransferhslidesback = true;
                    transferhslidesback = System.currentTimeMillis();
                    updatetransferhslidesback = false;
                }

                currentTilt = TiltState.UP;
                currentIntakeTwoBar = IntakeTwoBarState.IN;
                updatetimestampintakeup = true;
                currentTransfer = Transfer.TRANSFERON;
                updatevoltage = true;
            }
        }

        if ((System.currentTimeMillis() - transferhslidesback) > 50 && currentTransfer == Transfer.TRANSFERON && currentHslides != Hslides.INIT && currentHslides != Hslides.RUNTOINIT && currentIntakeTwoBar == IntakeTwoBarState.IN) {
            currentHslides = Hslides.RUNTOINIT;
            dontbringtiltup = false;
        }

        if (INIT == -30 && slidesdownmanual == true && slides == Slides.INIT && slidesdown == false) {
            if (Math.abs(robot.slides.getCurrentPosition() - currentslidepos) <= 100) {
                currentTwoBar = TwoBarState.COLLECT;
                slideCnt = 0;
                waitForSlides = System.currentTimeMillis();
                slidesdown = true;
            }
        }

        if (gamepad2.x && GO_OUT.canPress(timestamp)) {
            if (currentTwoBar == TwoBarState.COLLECT && slides != Slides.INIT) {
                    currentTwoBar = TwoBarState.DEPO;
                    CloseDepoClaws();
                } else if (slides != Slides.INIT && currentTwoBar == TwoBarState.DEPO) {
                currentdepoBClaw = depoBCLAW.OPEN;
            } else {
                currentHang = Hang.HANGUP;
            }
        }

        //transfer gamepad 2: button a, open intake door
        if (gamepad2.a && TRANSFER.canPress(timestamp)) {
            if (currentIntakeTwoBar == IntakeTwoBarState.IN && currentTwoBar == TwoBarState.COLLECT) {
                if (currentdepoFCLAW == depoFCLAW.OPEN || currentdepoBClaw == depoBCLAW.OPEN) {
                    CloseDepoClaws();
                } else if (currentIntakeDoor == IntakeDoorState.CLOSE) {
                    currentIntakeDoor = IntakeDoorState.OPEN;
                }
            } else if (currentTwoBar == TwoBarState.DEPO) {
                OpenDepoClaws();
            }
        }

        if (slides == Slides.ONE) {
            SlidesOne();
        } else if (slides == Slides.TWO) {
            SlidesTwo();
        } else if (slides == Slides.THREE) {
            SlidesThree();
        } else if (slides == Slides.REALINIT) {
            SlidesRealInit();
        }

        if (gamepad2.left_trigger > 0.1f) {
            slideCnt += Math.round(gamepad2.left_trigger * 20);
        }

        if (gamepad2.right_trigger > 0.1f) {
            slideCnt -= Math.round(gamepad2.right_trigger * 20);
        }

        if (gamepad2.dpad_down && LEVEL_ONE.canPress(timestamp)) {
            SlidesRunToOne();
        }

        if (gamepad2.dpad_right && LEVEL_TWO.canPress(timestamp)) {
            SlidesRunToTwo();
        }

        if (gamepad2.dpad_up && LEVEL_THREE.canPress(timestamp)) {
            SlidesRunToThree();
        }

        if (System.currentTimeMillis() - timestamp1 > 500 && runonce) {
            SlidesRealInitContinued();
            runonce = false;
        } else if (System.currentTimeMillis() - timestamp2 > 200 && runtwice) {
            runtwice = false;
            SlidesRunToInit();
        }

        if (currentIntakeDoor == IntakeDoorState.CLOSE) {
            robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_CLOSE);
        } else if (currentIntakeDoor == IntakeDoorState.OPEN) {
            robot.intakeDoor.setPosition(CenterStageConstants.INTAKE_DOOR_OPEN);
            intakestop = false;
        }

        if (currentTilt == TiltState.COLLECT && updateintakeforward == true) {
            robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DOWN);
            if (System.currentTimeMillis() - timestampintake > 100) {
                currentIntakeTwoBar = IntakeTwoBarState.COLLECT;
                currentIntake = IntakeState.FORWARD;
                updateintakeforward = false;
            }

        } else if (currentTilt == TiltState.IN) {
            robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_DEPO);
        } else if (currentTilt == TiltState.UP) {
            robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
            if (robot.intakeTwoBarAnalog.getVoltage() >= CenterStageConstants.MINIMUM_INTAKE_TWOBAR_VOLTAGE && currentHslides == Hslides.INIT) {
                updatevoltage = false;
                currentTilt = TiltState.IN;
                if (updatetimestampintakeup == true) {
                    timestampintakeup = System.currentTimeMillis();
                    updatetimestampintakeup = false;
                }
            }
        } else if (currentTilt == TiltState.UNDER_BRIDGE
                && currentIntakeTwoBar == IntakeTwoBarState.IN
                && currentTransfer == Transfer.TRANSFEROFF && updatetimestampintakedown == false) {
            robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_UP);
        } else if (currentTilt == TiltState.STACK5AND4) {
            robot.intakeTilt.setPosition(CenterStageConstants.INTAKE_TILT_5STACK);
        }

        if (currentTwoBar == TwoBarState.COLLECT) {
            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_IN);
            currentDepoTurn = depoTurn.INIT;
        } else if (currentTwoBar == TwoBarState.DEPO) {
            if (currentDepoTurn == depoTurn.MIDDLE || currentDepoTurn == depoTurn.INIT) {
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO);
            } else if (currentDepoTurn == depoTurn.LEFT) {
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
            } else if (currentDepoTurn == depoTurn.RIGHT) {
                robot.twoBar.setPosition(CenterStageConstants.TWOBAR_DEPO_TURNED);
            }

            if (gamepad2.left_stick_x > 0.2f) {
                currentDepoTurn = depoTurn.RIGHT;
            } else if (gamepad2.left_stick_x < -0.2f) {
                currentDepoTurn = depoTurn.LEFT;
            } else {
                currentDepoTurn = depoTurn.MIDDLE;
            }

        } else if (currentTwoBar == TwoBarState.FIX) {
            robot.twoBar.setPosition(CenterStageConstants.TWOBAR_FIXED);
            currentDepoTurn = depoTurn.INIT;
        }

        if (gamepad1.right_trigger > 0.2f && Fix_Pixels.canPress(timestamp) && slides != Slides.INIT) {
            if (currentTwoBar == TwoBarState.DEPO) {
                currentTwoBar = TwoBarState.FIX;
            } else if (currentTwoBar == TwoBarState.FIX) {
                currentTwoBar = TwoBarState.DEPO;
            }
        }

        if (currentIntakeTwoBar == IntakeTwoBarState.COLLECT) {
            robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_COLLECT);
        } else if (currentIntakeTwoBar == IntakeTwoBarState.IN) {
            robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_IN);

            if (currentTransfer == Transfer.TRANSFEROFF && currentTilt != TiltState.UNDER_BRIDGE) {
                currentTilt = TiltState.IN;
            }
        } else if (currentIntakeTwoBar == IntakeTwoBarState.MIDDLE) {
            robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_MIDDLE);
        } else if (currentIntakeTwoBar == IntakeTwoBarState.STACK5AND4) {
            robot.intakeTwoBar.setPosition(CenterStageConstants.INTAKE_TWOBAR_5STACK);
        }

        if ((System.currentTimeMillis() - timestampintakeup) > 250 && currentTilt == TiltState.IN && currentTransfer == Transfer.TRANSFERON) {
            currentIntakeDoor = IntakeDoorState.OPEN;
        }

        if ((System.currentTimeMillis() - timestampintakeup) > 1000 && currentTilt == TiltState.IN && currentTransfer == Transfer.TRANSFERON) {
            currentIntake = IntakeState.STOP;
            currentTransfer = Transfer.TRANSFEROFF;
        }

        if (currentDrone == Drone.DRONEREST) {
            robot.droneLauncher.setPosition(CenterStageConstants.DRONE_REST);
        } else if (currentDrone == Drone.DRONELAUNCH) {
            robot.droneLauncher.setPosition(CenterStageConstants.DRONE_LAUNCH);
        }

        if (currentHang == Hang.HANGUP) {
            robot.hang.setPosition(CenterStageConstants.HANGUP);
        }

        if (currentHang == Hang.HANGDOWN) {
            robot.hang.setPosition(CenterStageConstants.HANGDOWN);
        }

//      if (slides == Slides.ONE && Math.abs(robot.slides.getCurrentPosition() - CenterStageConstants.LEVELONE) <= 25 && slidesdownmanual == false) {
//            currentTwoBar = TwoBarState.DEPO;
//        }

//        if (slides == Slides.TWO && Math.abs(robot.slides.getCurrentPosition() - CenterStageConstants.LEVELTWO) <= 25 && slidesdownmanual == false) {
//            currentTwoBar = TwoBarState.DEPO;
//        }

//        if (slides == Slides.THREE && Math.abs(robot.slides.getCurrentPosition() - CenterStageConstants.LEVELTHREE) <= 25 && slidesdownmanual == false) {
//            currentTwoBar = TwoBarState.DEPO;
//        }

        if (currentTwoBar == TwoBarState.COLLECT && robot.slides.getCurrentPosition() >= CenterStageConstants.MINIMUMSLIDE && slidesdownmanual == false && slides != Slides.INIT && slides != Slides.REALINIT && slidesdown == false && bringtwobarout == true) {
            currentTwoBar = TwoBarState.DEPO;
            if (Math.abs(gamepad2.left_stick_x) < 0.2f) {
                currentDepoTurn = depoTurn.MIDDLE;
            }
        }

        if (gamepad1.b) {
            currentDrone = Drone.DRONELAUNCH;
        } else {
            currentDrone = Drone.DRONEREST;
        }

        if (gamepad1.dpad_left && TILT_SERVO_DEPO.canPress(timestamp) && currentIntakeTwoBar == IntakeTwoBarState.IN && currentHslides == Hslides.INIT) {
            currentTilt = TiltState.IN;
        }

        if (!robot.slides.isBusy()) {
            robot.slides.setPower(0f);
        }

        if (!robot.slides.isBusy()) {
            robot.slides.setPower(0f);
        }

        if (!robot.slideSwitch.isTouch() && slides == Slides.INIT) {
            SlidesInit();
        }

        if (slides == Slides.INIT && slidesdown == true && System.currentTimeMillis() - waitForSlides >= 100) {
            robot.slides.setTargetPosition(INIT);
            robot.slides.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            OpenDepoClaws();
            robot.slides.setPower(1f);
            slidesdownmanual = false;
        }

        if (gamepad1.left_bumper && Hslidesout.canPress(timestamp)) {
                hslidepos = 1;
                hslidecnt = 0;
                currentHslides = Hslides.PRESET;
        } else if (gamepad1.left_trigger > 0.2 && SLIDESOUT.canPress(timestamp)) {
                hslidepos = 2;
                hslidecnt = 0;
                currentHslides = Hslides.PRESET;
        } else if (gamepad1.y && Hslidesin.canPress(timestamp)){
            currentHslides = Hslides.RUNTOINIT;
            dontbringtiltup = true;
        }

        if ((currentHslides == Hslides.PRESET) && ((robot.hslides.getCurrentPosition() > 400) || (gamepad2.b && GO_DOWN.canPress(timestamp))) && currentIntakeTwoBar == IntakeTwoBarState.IN && bringintakedownhslides == true) {
            if (currentTilt == TiltState.UNDER_BRIDGE || currentTilt == TiltState.UP && overridebridge == false) {
                overridebridge = true;
                currentTilt = TiltState.IN;
                timestampoverridebridge = System.currentTimeMillis();
            }

            else {
                currentdepoFCLAW = depoFCLAW.OPEN;
                currentdepoBClaw = depoBCLAW.OPEN;
                currentIntakeDoor = IntakeDoorState.CLOSE;
                currentIntakeTwoBar = IntakeTwoBarState.MIDDLE;
                waitForIntakeMiddle = System.currentTimeMillis();
                updatetimestampintakedown = true;
                updateintakeforward = true;
            }
        }

        if (currentHslides == Hslides.INIT) {
            HslidesInit();
        } else if (currentHslides == Hslides.PRESET) {
            HslidesPreset();
        } else if (currentHslides == Hslides.RUNTOINIT) {
            HslidesRunToInit();
        }

        if (currentDepoTurn == depoTurn.INIT) {
            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_INIT);
        } else if (currentDepoTurn == depoTurn.MIDDLE) {
            robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_MIDDLE);
        } else if (currentDepoTurn == depoTurn.LEFT) {
            if (extremedepoturn == false) {
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT);
            } else {
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_LEFT_EXTREME);
            }
        } else if (currentDepoTurn == depoTurn.RIGHT) {
            if (extremedepoturn == false) {
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_RIGHT);
            } else if (extremedepoturn == true) {
                robot.depoTurn.setPosition(CenterStageConstants.DEPO_TURN_RIGHT_EXTREME);
            }
        }

        if (currentdepoBClaw == depoBCLAW.CLOSE) {
            robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_CLOSE);
        } else if (currentdepoBClaw == depoBCLAW.OPEN) {
            robot.depoBClaw.setPosition(CenterStageConstants.DEPO_BCLAW_OPEN);
        }

        if (currentdepoFCLAW == depoFCLAW.CLOSE) {
            robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_CLOSE);
        } else if (currentdepoFCLAW == depoFCLAW.OPEN) {
            robot.depoFClaw.setPosition(CenterStageConstants.DEPO_FCLAW_OPEN);
        }

        if (gamepad2.right_stick_button && ninetydegturn.canPress(timestamp) && slides != Slides.INIT) {
            extremedepoturn = !extremedepoturn;
        } else if (gamepad2.right_stick_button && ninetydegturn.canPress(timestamp)){
            intakestop = !intakestop;
        }

        if (gamepad1.dpad_up && slides == Slides.INIT && currentHslides == Hslides.INIT && STACKTOP.canPress(timestamp)) {
            currentIntakeTwoBar = IntakeTwoBarState.STACK5AND4;
            currentTilt = TiltState.STACK5AND4;
            currentIntake = IntakeState.FORWARD;
        }

        if (firstcycle) {
            telemetry.addData("Cycle Time", System.currentTimeMillis() - timestamp);
            firstcycle = false;
        }
    }
    @Override
    public void stop() {
        for (int i = 0; i < 5; i++) {
            robot.leds[i].off();
            robot.leds[i].draw();
        }

        robot.close();
        sensorThreadCS.running = false;
        ledThreadCS.running = false;
    }
}
