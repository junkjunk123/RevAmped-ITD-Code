package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.Rev2mDistanceSensor;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.MathUtil.MovingAverage;

@Disabled
@Config
@TeleOp(name = "DistanceSensorTester", group = "Test")
//@Disabled
public class DistanceSensorTest extends LinearOpMode {
    private AnalogInput sensor;
    private double minDistance, maxDistance;
    private int trials = 0;
    private double dist = 0;
    private boolean go = true;
    private Scheduler scheduler;
    private Telemetry telemetryA;
    private MovingAverage avg;
    public static int requiredTrials = 40;

    @Override
    public void runOpMode() throws InterruptedException {
        sensor = hardwareMap.get(AnalogInput.class, "ultrasonic");
        scheduler = new Scheduler();
        telemetryA = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        waitForStart();
        double voltage = sensor.getVoltage();
        minDistance = voltage;
        maxDistance = voltage;
        avg = new MovingAverage(100);

        while(opModeIsActive()) {
            scheduler.update();

            if (trials < requiredTrials && go) {
                go = false;
                trials++;
                dist = sensor.getVoltage();

                if (dist > maxDistance) {maxDistance = dist;}
                else if (dist < minDistance) {minDistance = dist;}

                avg.addData(dist);
                scheduler.add(new Delay(200, () -> go = true));
            }

            telemetryA.addData("complete", trials >= requiredTrials);
            telemetryA.addData("Distance", sensor.getVoltage());
            telemetryA.addData("min", minDistance);
            telemetryA.addData("max",maxDistance);
            telemetryA.addData("average",avg.getMovingAverageForNum());
            telemetryA.update();
            idle();
        }
    }
}
