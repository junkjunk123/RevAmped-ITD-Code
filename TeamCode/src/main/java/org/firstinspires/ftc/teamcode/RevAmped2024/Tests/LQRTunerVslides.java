package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.util.CustomPIDFCoefficients;
import com.pedropathing.util.PIDFController;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang.TeleOpMecanumDrive;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwVoltageSensor;
import revAmped.components.MathUtil.LQR.CustomLQRCoefficients;
import revAmped.components.MathUtil.LQR.LQRController;
import revAmped.components.MathUtil.SquIDController;

@Config
@TeleOp(name = "LQRTunerVslides", group = "Test")
public class LQRTunerVslides extends OpMode {
    private HwSlide left;
    private HwSlide right;
    public static double posTol = 0.75, velTol = 3, accTol = 25, RMult = 0.25, F = 0.25f;
    private LQRController controller;
    public static int targetPosition = 820;

    @Override
    public void init() {
        left = new HwSlide(hardwareMap, "vslideMotorLeft", DcMotorSimple.Direction.REVERSE);
        right = new HwSlide(hardwareMap, "vslideMotorRight", DcMotorSimple.Direction.FORWARD);
        controller = new LQRController(new CustomLQRCoefficients(posTol, velTol, accTol, RMult));
        left.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        right.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        controller.setTargetPosition(targetPosition);
    }

    @Override
    public void loop() {
        left.update();
        right.update();

        int currentPos = left.getCurrentPosition();

        CustomLQRCoefficients coefficients = new CustomLQRCoefficients(posTol, velTol, accTol, RMult);
        telemetry.addData("update", controller.getCoefficients().equals(coefficients));
        controller.updateCoefficients(coefficients);
        controller.setTargetPosition(targetPosition);

        double power = controller.run(currentPos);
        left.setPower(power + F * Math.signum(targetPosition - currentPos));
        right.setPower(power + F * Math.signum(targetPosition - currentPos));

        telemetry.addData("slidePos",currentPos);
        telemetry.addData("target",targetPosition);
        telemetry.addData("power",power);
        telemetry.addData("powerLeft",left.motor.getPower());
        telemetry.addData("powerRight",right.motor.getPower());
        telemetry.addData("error",targetPosition - currentPos);
        telemetry.update();
    }
}
