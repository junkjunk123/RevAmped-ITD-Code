package org.firstinspires.ftc.teamcode.RevAmped2022.Tests;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "LidarSensorTester", group = "Test")
@Disabled
public class LidarSensorTester extends LinearOpMode {

    private DistanceSensor distanceSensorLeft;
    private DistanceSensor distanceSensorRight;

    @Override
    public void runOpMode() throws InterruptedException {

        double distanceBackmax = 0, distanceBackmin = 1000000, distanceBacknew = 0;

        telemetry.addData(">>", "Press start to continue");
        telemetry.update();

        long timestamp1 = System.currentTimeMillis();

        distanceSensorLeft = hardwareMap.get(DistanceSensor.class, "LeftLidarSensor");
        distanceSensorRight = hardwareMap.get(DistanceSensor.class, "RightLidarSensor");

        waitForStart();

        while(opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            distanceBacknew = (distanceSensorLeft.getDistance(DistanceUnit.INCH) + distanceSensorRight.getDistance(DistanceUnit.INCH))/2;

            if (timeStamp - timestamp1 < 2500 && distanceBacknew > 0 && distanceBacknew < 100) {
                if (distanceBackmax < distanceBacknew) {
                    distanceBackmax = distanceBacknew;
                } else if (distanceBackmin > distanceBacknew) {
                    distanceBackmin = distanceBacknew;
                }
            }

            telemetry.addData("Distance Right", (distanceBackmax+distanceBackmin)/2);
            telemetry.addData("Variance Right", distanceBackmax - distanceBackmin);
            telemetry.addData("Max Right",distanceBackmax);
            telemetry.addData("Min Right",distanceBackmin);
            telemetry.addData("currentdistance",distanceBacknew);

            telemetry.update();
            idle();
        }
    }
}
