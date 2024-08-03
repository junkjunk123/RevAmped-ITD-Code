package org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.Centerstage;

import static java.lang.Thread.sleep;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;

public class SensorThreadCS implements Runnable {

    public RobotRevAmpedCS robot;
    public volatile boolean running = true;
    public double distancefrombackboard;
    public boolean pixelinrobot = false;
    public SensorThreadCS(RobotRevAmpedCS robotRevAmpedCS) {
        robot = robotRevAmpedCS;
    }

    @Override
    public void run() {

        while (running) {

            if (CSTeleOp.currentIntake != CSTeleOp.IntakeState.STOP) {
                if (robot.intakeSensor.getVoltage() > 1) {
                    pixelinrobot = false;
                } else {
                    pixelinrobot = true;
                }
            }

            try {
                sleep(200);
            } catch (InterruptedException e) {
                throw new RuntimeException(e);
            }
        }

        if (CSTeleOp.slides == CSTeleOp.slides && CSTeleOp.currentIntake != CSTeleOp.IntakeState.STOP) {
            running = false;
        } else {
            running = true;
        }
    }
}