package org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.Centerstage;

import static java.lang.Thread.sleep;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

public class LEDThreadCS implements Runnable {

    public RobotRevAmpedCS robot;
    public volatile boolean running = true;
    public LEDThreadCS (RobotRevAmpedCS robotRevAmpedCS) {
        robot = robotRevAmpedCS;
    }
    @Override
    public void run() {

        while (running) {
            //green
            if(CSTeleOp.sensorThreadCS.pixelinrobot == true){
                robot.leds[0].on();
            } else{
                robot.leds[0].off();
            }

            if (CSTeleOp.sensorThreadCS.distancefrombackboard < CenterStageConstants.maxdistance){
                robot.leds[2].on();
            } else {
                robot.leds[2].off();
            }

            robot.leds[0].update();
            robot.leds[2].update();

            try {
                sleep(200);
            } catch (InterruptedException e) {
                throw new RuntimeException(e);
            }
        }

    }
}