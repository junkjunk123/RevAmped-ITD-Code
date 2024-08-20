package org.firstinspires.ftc.teamcode.pedroPathing.localization.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedroPathing.follower.CSAutoSensorsPedro;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.PoseUpdater;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;


/**
 * This is the ForwardTuner OpMode. This tracks the forward movement of the robot and displays the
 * necessary ticks to inches multiplier. This displayed multiplier is what's necessary to scale the
 * robot's current distance in ticks to the specified distance in inches. So, to use this, run the
 * tuner, then pull/push the robot to the specified distance using a ruler on the ground. When you're
 * at the end of the distance, record the ticks to inches multiplier. Feel free to run multiple trials
 * and average the results. Then, input the multiplier into the forward ticks to inches in your
 * localizer of choice.
 * You can adjust the target distance on FTC Dashboard: 192/168/43/1:8080/dash
 */
@Autonomous(name = "Distance Sensor Tuner", group = "Autonomous Pathing Tuning")
@Disabled
public class DistanceSensorTuner extends OpMode {

    RobotRevAmpedCS robot;
    PoseUpdater poseUpdater;


    /**
     * This initializes the PoseUpdater as well as the FTC Dashboard telemetry.
     */
    @Override
    public void init() {
        robot = new RobotRevAmpedCS(this);
        poseUpdater = new PoseUpdater(hardwareMap);
    }

    /**
     * This updates the robot's pose estimate, and updates the FTC Dashboard telemetry with the
     * calculated multiplier and draws the robot.
     */
    @Override
    public void loop() {
        poseUpdater.update();

        double rightdistance;
//        if (robot.BackUltrasonicSensor.getVoltage() < 1.5) {
//            telemetry.addData("BackUltrasonicSensor",(robot.BackUltrasonicSensor.getVoltage()-0.3385)/0.0085+17);
//            telemetry.addData("RightUltrasonicSensor",(robot.RightUltrasonicSensor.getVoltage()-0.208)*4/0.0365+6);
//        } else {
            rightdistance = 0.0;
//        }
        telemetry.update();
        for (int i=0; i<100000000; ++i);
    }
}
