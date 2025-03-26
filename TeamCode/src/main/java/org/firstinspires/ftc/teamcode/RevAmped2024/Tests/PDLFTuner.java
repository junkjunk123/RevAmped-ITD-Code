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

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang.TeleOpMecanumDrive;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.MathUtil.PDLFController;

@Disabled
@Config
@TeleOp(name = "PDLFCalibrater", group = "Test")
public class PDLFTuner extends OpMode {
    private DcMotorEx slides;
    private float prevP = 0, prevD = 0, prevL = 0, prevF = 0;
    public static float P = 0, D = 0, L = 0, F = 0;
    private PDLFController controller;
    public static int targetPosition = 400;
    public static boolean homed = false;
    private TeleOpMecanumDrive drive;

    @Override
    public void init() {
        slides = hardwareMap.get(DcMotorEx.class, "hslides");
        controller = new PDLFController(P, D, L, F, () -> homed, -0.1);
        prevP = P;
        prevD = D;
        prevL = L;
        prevF = F;
        slides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        slides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        drive = new TeleOpMecanumDrive(this, ITDConstants.DIRECTIONS);
    }

    @Override
    public void loop() {
        if (prevP != P || prevL != L || prevD != D || prevF != F) {
            prevP = P;
            prevL = L;
            prevD = D;
            prevF = F;

            controller.updateConstants(P, D, L, F);
        }

        int currentPos = slides.getCurrentPosition();
        controller.setTargetPosition(targetPosition);
        slides.setPower(controller.run(currentPos));

        double y = -gamepad1.left_stick_y; // Remember, this is reversed!
        double x = gamepad1.left_stick_x * 1.1; // this is strafing
        double rx = gamepad1.right_stick_x;

        // Denominator is the largest motor power (absolute value) or 1
        // This ensures all the powers maintain the same ratio, but only when
        // at least one is out of the range [-1, 1]
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double leftFrontPower = (y + x + rx) / denominator;
        double leftRearPower = (y - x + rx) / denominator;
        double rightFrontPower = (y - x - rx) / denominator;
        double rightRearPower = (y + x - rx) / denominator;

        drive.setPowers(leftFrontPower, leftRearPower, rightFrontPower, rightRearPower);

        telemetry.addData("slidePos",currentPos);
        telemetry.addData("target",targetPosition);
        telemetry.update();
    }
}
