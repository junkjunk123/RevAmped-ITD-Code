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

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwVoltageSensor;
import revAmped.components.MathUtil.LQR.CustomLQRCoefficients;
import revAmped.components.MathUtil.LQR.LQRController;
import revAmped.components.MathUtil.SquIDController;
import revAmped.util.Range;

@Config
@TeleOp(name = "LQRTunerVslides", group = "Test")
public class LQRTunerVslides extends OpMode {
    private HwSlide left;
    private HwSlide right;
    public static double posTol = 0.75, velTol = 3, RMult = 0.25, F = 0.25f;
    private LQRController controller;
    public static int targetPosition = 820;
    private double vel = 0;
    private Scheduler scheduler = new Scheduler();

    @Override
    public void init() {
        left = new HwSlide(hardwareMap, "vslideMotorLeft", DcMotorSimple.Direction.REVERSE);
        right = new HwSlide(hardwareMap, "vslideMotorRight", DcMotorSimple.Direction.FORWARD);
        controller = new LQRController(new CustomLQRCoefficients(posTol, velTol, RMult));
        left.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        right.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        controller.setTargetPosition(targetPosition);
    }

    @Override
    public void start() {
        /*
        left.setPower(1f);
        right.setPower(1f);
        scheduler.add(new Delay(250, () -> {
            vel = left.getVelocity();
            left.stop();
            right.stop();
        }));

         */
    }

    @Override
    public void loop() {
        scheduler.update();
        left.update();
        right.update();

        int currentPos = left.getCurrentPosition();

        CustomLQRCoefficients coefficients = new CustomLQRCoefficients(posTol, velTol, RMult);
        telemetry.addData("update", controller.getCoefficients().equals(coefficients));
        controller.updateCoefficients(coefficients);
        controller.setTargetPosition(targetPosition);

        double sigmoid = Range.scale((double) currentPos / targetPosition, 0, 1, -6, 6);
        sigmoid = 1/(1 + Math.exp(-sigmoid));
        double power = Math.sqrt(Math.abs(targetPosition - currentPos)) * Math.signum(targetPosition - currentPos) * (1 - sigmoid) + sigmoid * Math.at;
        //left.setPower(50 * power + F * Math.signum(targetPosition - currentPos));
        //right.setPower(50 * power + F * Math.signum(targetPosition - currentPos));
        left.setPower(Math.sqrt(Math.abs(targetPosition - currentPos)) * Math.signum(targetPosition - currentPos) + );

        telemetry.addData("slidePos",currentPos);
        telemetry.addData("target",targetPosition);
        telemetry.addData("power",power);
        telemetry.addData("vel",vel);
        telemetry.addData("powerLeft",left.motor.getPower());
        telemetry.addData("powerRight",right.motor.getPower());
        telemetry.addData("error",targetPosition - currentPos);
        telemetry.update();
    }
}
