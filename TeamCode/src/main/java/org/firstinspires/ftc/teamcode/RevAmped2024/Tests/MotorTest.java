package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import revAmped.components.GamepadDevices.RevAmpedGamepad;

@Config
@TeleOp(name = "MotorTest", group = "Test")
public class MotorTest extends OpMode {
    private DcMotor motor;
    public static int port = 0;
    private RevAmpedGamepad gamepad;
    private int prevPort = 0;
    public static boolean isControlHub = false;

    @Override
    public void init() {
        if (!isControlHub) {
            motor = hardwareMap.get(DcMotor.class, "motor" + port);
        } else {
            motor = hardwareMap.get(DcMotor.class, "motor" + (port + 4));
        }
        gamepad = new RevAmpedGamepad(gamepad1);
        prevPort = port;
    }

    @Override
    public void loop() {
        if (prevPort != port) {
            motor.setPower(0);
            if (!isControlHub) {
                motor = hardwareMap.get(DcMotor.class, "motor" + port);
            } else {
                motor = hardwareMap.get(DcMotor.class, "motor" + (port + 4));
            }
            prevPort = port;
        }

        if (gamepad.a.isPress()) {
            motor.setPower(1);
        } else if (gamepad.b.isPress()) {
            motor.setPower(-1);
        } else if (gamepad.x.isPress()) {
            motor.setPower(0);
        }
    }
}
