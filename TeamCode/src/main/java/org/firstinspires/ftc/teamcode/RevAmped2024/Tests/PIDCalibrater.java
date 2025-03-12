package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.util.CustomPIDFCoefficients;
import com.pedropathing.util.PIDFController;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import revAmped.util.Range;

@Disabled
@Config
@TeleOp(name = "PIDCalibrater", group = "Test")
public class PIDCalibrater extends OpMode {
    private DcMotorEx slides;
    private float prevP = 0, prevI = 0, prevD = 0, prevF = 0;
    public static float P = 0, I = 0, D = 0, F = 0;
    private PIDFController controller;
    public static int targetPosition = 400;

    @Override
    public void init() {
        slides = hardwareMap.get(DcMotorEx.class, "slides");
        controller = new PIDFController(new CustomPIDFCoefficients(P, I, D, F));
        prevP = P;
        prevD = D;
        prevI = I;
        prevF = F;
        slides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        slides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
        if (prevP != P || prevI != I || prevD != D || prevF != F) {
            prevP = P;
            prevI = I;
            prevD = D;
            prevF = F;

            controller.setCoefficients(new CustomPIDFCoefficients(P, I, D, F));
        }

        double slidePos = slides.getCurrentPosition();
        controller.setTargetPosition(targetPosition);
        controller.updatePosition(slidePos);
        slides.setPower(Range.clip(controller.runPIDF(), 0, 1));

        telemetry.addData("slidePos",slidePos);
        telemetry.addData("target",targetPosition);
        telemetry.update();
    }
}
