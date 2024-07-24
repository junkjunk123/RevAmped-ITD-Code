package org.firstinspires.ftc.teamcode.RevAmped2022.Tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import revAmped.components.RobotRevAmpedCS;

@TeleOp(name = "UltrasonicSensorTester", group = "Test")
//@Disabled
public class UltrasonicSensorTester extends LinearOpMode {

    private RobotRevAmpedCS robot;

    @Override
    public void runOpMode() throws InterruptedException {

        robot = new RobotRevAmpedCS(this);

        double distanceBackmax = -1, distanceBackmin = 10, distanceBacknew = 0;
        double distanceRightmax = -1, distanceRightmin = 10, distanceRightnew = 0;

        telemetry.addData(">>", "Press start to continue");
        telemetry.update();

        long timestamp1 = System.currentTimeMillis();

        waitForStart();

        while(opModeIsActive()) {
            long timeStamp = System.currentTimeMillis();

            distanceBacknew = robot.BackUltrasonicSensor.getVoltage();
            distanceRightnew = robot.RightUltrasonicSensor.getVoltage();

            if (timeStamp - timestamp1 < 2500) {
                if (distanceBackmax < distanceBacknew && distanceBacknew < 1.5) {
                    distanceBackmax = distanceBacknew;
                } else if (distanceBackmin > distanceBacknew) {
                    distanceBackmin = distanceBacknew;
                }

                if (distanceRightmax < distanceRightnew && distanceRightnew < 1.5) {
                    distanceRightmax = distanceRightnew;
                } else if (distanceRightmin > distanceRightnew && distanceRightnew > 0) {
                    distanceRightmin = distanceRightnew;
                }
            }

            telemetry.addData("Distance Right", (distanceRightmax+distanceRightmin)/2);
            telemetry.addData("Variance Right", distanceRightmax - distanceRightmin);
            telemetry.addData("Max Right",distanceRightmax);
            telemetry.addData("Min Right",distanceRightmin);
            telemetry.addData("currentdistance",distanceRightnew);

            telemetry.update();
            idle();
        }
    }
}
