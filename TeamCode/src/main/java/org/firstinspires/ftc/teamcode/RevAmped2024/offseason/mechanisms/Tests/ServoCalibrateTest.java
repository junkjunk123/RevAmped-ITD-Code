package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Robot;

import java.text.DecimalFormat;
import java.util.List;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.Misc.OpModeType;
import revAmped.components.Misc.RevAmpedOpMode;
import revAmped.components.Misc.RevAmpedTestOpMode;

@Config
@TeleOp(name = "ServoCalibrateTest", group = "Test")
public class ServoCalibrateTest extends RevAmpedTestOpMode {
    private Servo servo;
    private int posJoy1;
    private long timeStamp = 0;
    private RevAmpedGamepad gamepad_1;
    public static int denominator = 255;
    public static int TICK_CHANGE = 1;
    private final static DecimalFormat numberFormatter = new DecimalFormat("#.###");
    private Telemetry telemetryA;
    private boolean singleTickMode = false;
    private int selectedPort = 0;
    private List<String> servos;
    private String currentServo;
    private HardwareMap hwMap;

    @Override
    public void RevAmpedInit() {
        servos = List.of("intakeArm","intakeClaw","intakeTilt","intakeWrist","intakeTurret","hlock","depoArm","depoTilt","depoClaw","depoMGN");
    }

    @Override
    public void RevAmpedInitLoop() {
        gamepad_1.update();
        telemetryA.addData("servo", servos.get(selectedPort));
        telemetryA.update();

        if (gamepad_1.dpad_up.isPress()) {
            selectedPort++;
            selectedPort %= 6;
            if (selectedPort < 0) {
                selectedPort += 6;
            }
        }

        if (gamepad_1.dpad_down.isPress()) {
            selectedPort--;
            selectedPort %= 6;
            if (selectedPort < 0) {
                selectedPort += 6;
            }
        }
    }

    @Override
    public void RevAmpedStart() {
        currentServo = servos.get(selectedPort);
        servo = hwMap.get(Servo.class, currentServo);
        int initialPos = (int) servo.getPosition() * 255;
        if (initialPos == 0) {
            posJoy1 = denominator / 2;
        } else {
            posJoy1 = initialPos;
        }
    }

    @Override
    public void RevAmpedLoop() {
        if (!singleTickMode) {
            if (gamepad1.x && Button.BTN_MINUS.canPress4Short(timeStamp)) {
                posJoy1 -= TICK_CHANGE;
            } else if (gamepad1.b && Button.BTN_PLUS.canPress4Short(timeStamp)) {
                posJoy1 += TICK_CHANGE;
            }
        } else {
            if (gamepad1.x && Button.BTN_MINUS.canPress(timeStamp)) {
                posJoy1 -= TICK_CHANGE;
            } else if (gamepad1.b && Button.BTN_PLUS.canPress(timeStamp)) {
                posJoy1 += TICK_CHANGE;
            }
        }

        if (gamepad1.y && Button.BTN_MAX.canPress(timeStamp)) {
            singleTickMode = !singleTickMode;
        } else if (gamepad1.right_stick_button && Button.BTN_MID.canPress(timeStamp)) {
            posJoy1 = 128;
        }

        posJoy1 = Range.clip(posJoy1, 0, denominator);
        servo.setPosition((float) posJoy1 / denominator);

        if (gamepad_1.right_bumper.isPress()) {
            TICK_CHANGE += 5;
            TICK_CHANGE = Range.clip(TICK_CHANGE, 1, 100);
        } else if (gamepad_1.left_bumper.isPress()) {
            TICK_CHANGE -= 5;
            TICK_CHANGE = Range.clip(TICK_CHANGE, 1, 100);
        } else if (gamepad_1.right_stick_button.isPress()) {
            TICK_CHANGE = 1;
        }

        if (gamepad_1.dpad_up.isPress()) {
            selectedPort++;
            selectedPort %= 6;
            if (selectedPort < 0) {
                selectedPort += 6;
            }
            currentServo = servos.get(selectedPort);
            servo = hwMap.get(Servo.class, currentServo);
        }

        if (gamepad_1.dpad_down.isPress()) {
            selectedPort--;
            selectedPort %= 6;
            if (selectedPort < 0) {
                selectedPort += 6;
            }
            currentServo = servos.get(selectedPort);
            servo = hwMap.get(Servo.class, currentServo);
        }

        telemetryA.addData("Servo", currentServo);
        telemetryA.addData("singleTickMode",singleTickMode);
        telemetryA.addData("Position", Integer.toString(posJoy1));
        telemetryA.addData("TICK_CHANGE",TICK_CHANGE);
        telemetryA.addData("PWM",
                Integer.toString((int) (posJoy1*1805.2/255f+591.68)));
        telemetryA.update();
    }

    @Override
    public void update() {
        gamepad_1.update();
        timeStamp = System.currentTimeMillis();
    }

    @Override
    public OpModeType getOpModeType() {
        return Robot.OpModeType.TEST;
    }

    @Override
    public void initialize(RevAmpedOpMode op) {
        gamepad_1 = new RevAmpedGamepad(op.gamepad1);
        telemetryA = new MultipleTelemetry(op.telemetry, FtcDashboard.getInstance().getTelemetry());
        hwMap = op.hardwareMap;

        telemetryA.addData(">>", "Press start to continue");
        telemetryA.update();
    }
}
