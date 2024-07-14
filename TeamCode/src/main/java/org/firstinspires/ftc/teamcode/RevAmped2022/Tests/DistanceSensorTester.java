package org.firstinspires.ftc.teamcode.RevAmped2022.Tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "DistanceSensorTester", group = "Test")
//@Disabled
public class DistanceSensorTester extends LinearOpMode {

    private DistanceSensor distanceSensorLeft;
    private DistanceSensor distanceSensorRight;
    private double distanceLeft;
    private double distanceRight;
    @Override
    public void runOpMode() throws InterruptedException {
        distanceSensorLeft = hardwareMap.get(DistanceSensor.class, "distanceSensorLeft");
        distanceSensorRight = hardwareMap.get(DistanceSensor.class, "distanceSensorRight");

        telemetry.addData(">>", "Press start to continue");
        telemetry.update();

        waitForStart();

        while(opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            distanceLeft = distanceSensorLeft.getDistance(DistanceUnit.CM);
            distanceRight = distanceSensorRight.getDistance(DistanceUnit.CM);

            telemetry.addData("Distance Left", distanceLeft);
            telemetry.addData("Distance Right",distanceRight);
            telemetry.addData("Average",(distanceLeft+distanceRight)/2);

            telemetry.update();
            idle();
        }
    }
}
