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
    public static boolean isControlHub = false;

    @Override
    public void init() {
        if (!isControlHub) {
            motor = hardwareMap.get(DcMotor.class, "motor" + port);
        } else {
            motor = hardwareMap.get(DcMotor.class, "motor" + (port + 4));
        }
    }

    @Override
    public void loop() {
        motor.setPower(1f);

        telemetry.addData("power",motor.getPower());
    }
}
