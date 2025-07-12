package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Tests;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import revAmped.components.Misc.OpModeType;
import revAmped.components.Misc.RevAmpedOpMode;

@Config
@TeleOp(name = "MotorTest", group = "Test")
public class MotorTest extends RevAmpedOpMode {
    private DcMotor motor;
    public static int port = 0;
    public static boolean isControlHub = false;
    public static boolean isReversed;
    public static boolean stopped = false;
    public static float power = 1f;

    @Override
    public void RevAmpedInit() {
        if (!isControlHub) {
            motor = hardwareMap.get(DcMotor.class, "motor" + port);
        } else {
            motor = hardwareMap.get(DcMotor.class, "motor" + (port + 4));
        }
    }

    @Override
    public void RevAmpedLoop() {
        float power = 0;

        if (!stopped) {
            if (!isReversed) {
                power = MotorTest.power;
            } else {
                power = -1 * MotorTest.power;
            }
        }

        motor.setPower(power);

        telemetry.addData("power",motor.getPower());
    }

    @Override
    public void update() {
        telemetry.update();
    }

    @Override
    public OpModeType getOpModeType() {
        return new OpModeType() {
            @Override
            public boolean isTeleOp() {
                return true;
            }

            @Override
            public boolean isAuto() {
                return false;
            }

            @Override
            public boolean isTest() {
                return true;
            }
        };
    }
}
