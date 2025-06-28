package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Deposition.DepositionArm;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang.TeleOpMecanumDrive;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwVoltageSensor;
import revAmped.components.MathUtil.SquIDController;

@Disabled
@Config
@TeleOp(name = "V_HControlTuner", group = "Test")
public class V_HControlTuner extends OpMode {
    private HwSlide left;
    private HwSlide right;
    public static float P = 0.045f, A = 5, F = 0f;
    public static int targetPosition = ITDConstants.VSLIDE_HIGH_BASKET;

    @Override
    public void init() {
        left = new HwSlide(hardwareMap, "vslideMotorLeft", DcMotorSimple.Direction.REVERSE);
        right = new HwSlide(hardwareMap, "vslideMotorRight", DcMotorSimple.Direction.FORWARD);
        left.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        right.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
        left.update();
        right.update();

        int currentPos = left.getCurrentPosition();
        double power = F + P * Math.tanh(A * (targetPosition - currentPos)/ITDConstants.VSLIDE_HIGH_BASKET);
        left.setPower(power);
        right.setPower(power);

        telemetry.addData("slidePos",currentPos);
        telemetry.addData("error",targetPosition - currentPos);
        telemetry.addData("target",targetPosition);
        telemetry.addData("powerLeft",left.motor.getPower());
        telemetry.addData("powerRight",right.motor.getPower());
        telemetry.update();
    }
}
