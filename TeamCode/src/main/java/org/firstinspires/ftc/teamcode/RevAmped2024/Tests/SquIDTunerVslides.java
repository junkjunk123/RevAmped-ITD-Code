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
@TeleOp(name = "SquIDTunerVslides", group = "Test")
public class SquIDTunerVslides extends OpMode {
    private HwSlide left;
    private HwSlide right;
    public static float P = 0.045f, L = 0.19f, F = 0;
    private SquIDController controller;
    public static int targetPosition = 500;
    public static boolean homed = false;
    public static int deadZoneTolerance = 850;
    private TeleOpMecanumDrive drive;
    private HwVoltageSensor voltageSensor;

    @Override
    public void init() {
        left = new HwSlide(hardwareMap, "vslideMotorLeft", DcMotorSimple.Direction.REVERSE);
        right = new HwSlide(hardwareMap, "vslideMotorRight", DcMotorSimple.Direction.FORWARD);
        voltageSensor = new HwVoltageSensor(hardwareMap);
        controller = new SquIDController(P, L, F, 20);
        left.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        right.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        drive = new TeleOpMecanumDrive(this, ITDConstants.DIRECTIONS);
        controller.runToPosition(targetPosition, deadZoneTolerance);
    }

    @Override
    public void loop() {
        left.update();
        right.update();
        voltageSensor.update();

        controller.updateConstants(P, L, F);

        int currentPos = left.getCurrentPosition();
        controller.runToPosition(targetPosition, deadZoneTolerance);
        double power = controller.run(currentPos, true);
        left.setPower(power);
        right.setPower(power);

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
        telemetry.addData("powerLeft",left.motor.getPower());
        telemetry.addData("powerRight",right.motor.getPower());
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

    //F = 0, L = 0.15, P = 0.06, Deadzone = 20 -> Rung Depo
    //F = 0.10, L = 0, P = 0.10, Deadzone = 20 -> Basket Depo
}
