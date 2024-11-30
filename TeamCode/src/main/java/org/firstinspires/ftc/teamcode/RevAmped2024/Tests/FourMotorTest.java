package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import static com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_WITHOUT_ENCODER;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import java.text.DecimalFormat;

import revAmped.components.GamepadDevices.Button;
import revAmped.components.MathUtil.MovingAverage;

@TeleOp(name = "FourMotorTest", group = "Test")
public class FourMotorTest extends LinearOpMode {
    private DcMotorEx motor_rf;
    private DcMotorEx motor_rb;
    private DcMotorEx motor_lf;
    private DcMotorEx motor_lb;

    private final static DecimalFormat powerFormatter = new DecimalFormat("#.##");
    private final static DecimalFormat tickFormatter = new DecimalFormat("######.#");
    private final static float MIN_POWER_TICK = 0.01f;

    @Override
    public void runOpMode() throws InterruptedException {
        motor_rf = hardwareMap.get(DcMotorEx.class, "motor_rf");
        motor_rb = hardwareMap.get(DcMotorEx.class, "motor_rb");
        motor_lf = hardwareMap.get(DcMotorEx.class, "motor_lf");
        motor_lb = hardwareMap.get(DcMotorEx.class, "motor_lb");

        motor_rf.setMode(RUN_WITHOUT_ENCODER);
        motor_rb.setMode(RUN_WITHOUT_ENCODER);
        motor_lf.setMode(RUN_WITHOUT_ENCODER);
        motor_lb.setMode(RUN_WITHOUT_ENCODER);

        telemetry.addData(">>", "Press start to continue");
        telemetry.update();

        waitForStart();
        float power = 0.3f;
        while (opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            if (gamepad1.x && Button.BTN_MINUS.canPress4Short(timeStamp)) {
                power -= MIN_POWER_TICK;
            } else if (gamepad1.b && Button.BTN_PLUS.canPress4Short(timeStamp)) {
                power += MIN_POWER_TICK;
            } else if (gamepad1.y && Button.BTN_MAX.canPress(timeStamp)) {
                power = 1.0f;
            } else if (gamepad1.a && Button.BTN_MIN.canPress(timeStamp)) {
                power = 0.f;
            } else if (gamepad1.right_stick_button && Button.BTN_MID.canPress(timeStamp)) {
                power = 0.5f;
            }
            power = Range.clip(power, 0f, 1f);

            motor_rf.setPower(power);
            motor_rb.setPower(power);
            motor_lf.setPower(power);
            motor_lb.setPower(power);

            motor_lf.setDirection(DcMotorSimple.Direction.REVERSE);
            motor_lb.setDirection(DcMotorSimple.Direction.REVERSE);

            telemetry.addData("Power", powerFormatter.format(power));
            telemetry.addData("Motor_rf", tickFormatter.format(motor_rf.getVelocity()));
            telemetry.addData("Motor_rb", tickFormatter.format(motor_rb.getVelocity()));
            telemetry.addData("Motor_lf", tickFormatter.format(motor_lf.getVelocity()));
            telemetry.addData("Motor_lb", tickFormatter.format(motor_lb.getVelocity()));
            telemetry.addData("Adjust", "+: B -: X Max: Y Min: A Mid: RStick");

            telemetry.update();
            idle();
        }

        motor_rf.setPower(0);
        motor_rb.setPower(0);
        motor_lf.setPower(0);
        motor_lb.setPower(0);
    }
}