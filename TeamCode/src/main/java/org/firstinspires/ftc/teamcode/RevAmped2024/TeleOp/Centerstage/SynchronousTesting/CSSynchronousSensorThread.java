package org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.Centerstage.SynchronousTesting;

import static java.lang.Thread.sleep;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;

public class CSSynchronousSensorThread implements Runnable {

    public RobotRevAmpedCS robot;
    public volatile boolean running = true;
    public CSSynchronousSensorThread(RobotRevAmpedCS robotRevAmpedCS) {
        robot = robotRevAmpedCS;
    }

    @Override
    public void run() {

        while (running) {

            if (robot.intake.getPower() != 0 || robot.cycleState == RobotRevAmpedCS.CycleState.Intake) {
                if (robot.intakeSensor.getVoltage() > 1) {
                    robot.pixelsInRobot = false;
                } else {
                    robot.pixelsInRobot = true;
                }
            }

            try {
                sleep(200);
            } catch (InterruptedException e) {
                throw new RuntimeException(e);
            }
        }
    }
}