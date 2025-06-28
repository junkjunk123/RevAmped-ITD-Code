package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang.TeleOpMecanumDrive;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwVoltageSensor;
import revAmped.components.MathUtil.SquIDController;

@Disabled
@Config
@TeleOp(name = "H_HControlTuner", group = "Test")
public class H_HControlTuner extends OpMode {
    private HwSlide slides;
    private Servo lock;
    public static float P = 1f, A = 5, F = 0f;
    public static int targetPosition = ITDConstants.HSLIDES_MAX;

    @Override
    public void init() {
        lock = hardwareMap.get(Servo.class, "hlock");
        slides = new HwSlide(hardwareMap, "hslides", DcMotorSimple.Direction.FORWARD);
        slides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        slides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lock.setPosition(ITDConstants.HSLIDE_LOCK_UP);
    }

    @Override
    public void loop() {
        slides.update();
        int currentPos = slides.getCurrentPosition();
        double power = F + P * Math.tanh(A * (targetPosition - currentPos)/ITDConstants.HSLIDES_MAX);
        slides.setPower(power);

        telemetry.addData("slidePos",currentPos);
        telemetry.addData("error",targetPosition - currentPos);
        telemetry.addData("target",targetPosition);
        telemetry.addData("power",slides.motor.getPower());
        telemetry.update();
    }
}