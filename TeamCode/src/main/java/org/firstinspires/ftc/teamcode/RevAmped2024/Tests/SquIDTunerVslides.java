package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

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

    @Override
    public void init() {
        left = new HwSlide(hardwareMap, "vslideMotorLeft", DcMotorSimple.Direction.REVERSE);
        right = new HwSlide(hardwareMap, "vslideMotorRight", DcMotorSimple.Direction.FORWARD);
        controller = new SquIDController(P, L, F, 20);
        left.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        right.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        left.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        right.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        controller.runToPosition(targetPosition, deadZoneTolerance);
    }

    @Override
    public void loop() {
        left.update();
        right.update();

        controller.updateConstants(P, L, F);

        int currentPos = left.getCurrentPosition();
        controller.runToPosition(targetPosition, deadZoneTolerance);
        double power = controller.run(currentPos, true);
        left.setPower(power);
        right.setPower(power);

        telemetry.addData("slidePos",currentPos);
        telemetry.addData("target",targetPosition);
        telemetry.addData("powerLeft",left.getPower());
        telemetry.addData("powerRight",right.getPower());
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
