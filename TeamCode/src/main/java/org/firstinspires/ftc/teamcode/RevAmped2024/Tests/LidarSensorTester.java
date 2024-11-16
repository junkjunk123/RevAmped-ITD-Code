package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "LidarSensorTester", group = "Test")
public class LidarSensorTester extends LinearOpMode {

    private DistanceSensor distanceSensorLeft;

    @Override
    public void runOpMode() throws InterruptedException {

        double distanceBackmax = 0, distanceBackmin = 1000000, distanceBacknew = 0;

        telemetry.addData(">>", "Press start to continue");
        telemetry.update();

        long timestamp1 = System.currentTimeMillis();

        distanceSensorLeft = hardwareMap.get(DistanceSensor.class, "clawDistance");

        waitForStart();

        while(opModeIsActive()) {
            telemetry.addData("distance",distanceSensorLeft.getDistance(DistanceUnit.INCH));

            telemetry.update();
            idle();
        }
    }
}
