package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.DriveTrainAndHang.TeleOpMecanumDrive;
import org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Hardware.HwSlide;
import revAmped.components.Hardware.HwVoltageSensor;
import revAmped.components.MathUtil.SquIDController;

@Disabled
@Config
@TeleOp(name = "HslideSquIDTuner", group = "Test")
public class SquIDTunerHslides extends OpMode {
    private HwSlide slides;
    public static float P = 0.06f, L = 0.2f, F = 0;
    private SquIDController controller;
    public static int targetPosition = ITDConstants.HSLIDES_MAX;
    public static boolean homed = false;
    private TeleOpMecanumDrive drive;
    private HwVoltageSensor voltageSensor;

    @Override
    public void init() {
        slides = new HwSlide(hardwareMap, "hslides", DcMotorSimple.Direction.FORWARD);
        voltageSensor = new HwVoltageSensor(hardwareMap);
        controller = new SquIDController(P, L, F, 10);
        slides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        slides.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        drive = new TeleOpMecanumDrive(this, ITDConstants.DIRECTIONS);
        controller.runToPosition(targetPosition, 2);
    }

    @Override
    public void loop() {
        slides.update();
        voltageSensor.update();

        controller.updateConstants(P, L, F);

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
        telemetry.addData("power",slides.motor.getPower());
        telemetry.addData("sqrt",controller.sqrt(targetPosition - currentPos));
        telemetry.addData("lowerLim",controller.lowerLimit(targetPosition - currentPos));
        telemetry.addData("deadzonetolerance",controller.getDeadzoneTolerance());
        telemetry.addData("lowLim",lowerLimit(targetPosition - currentPos));
        telemetry.addData("kl",controller.getkL());
        telemetry.addData("kf",controller.getkF());
        telemetry.update();
    }

    private double lowerLimit(double error) {
        double l = 0;
        if (Math.abs(error) > 2){
            l = Math.signum(error) * L;
        }

        return l;
    }
}
