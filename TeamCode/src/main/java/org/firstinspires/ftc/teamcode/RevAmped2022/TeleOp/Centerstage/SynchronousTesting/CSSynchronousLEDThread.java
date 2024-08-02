package org.firstinspires.ftc.teamcode.RevAmped2022.TeleOp.Centerstage.SynchronousTesting;

import static java.lang.Thread.sleep;

import revAmped.components.RobotRevAmpedCS;
import revAmped.config.CenterStageConstants;

public class CSSynchronousLEDThread implements Runnable {

    public RobotRevAmpedCS robot;
    public volatile boolean running = true;
    public CSSynchronousLEDThread (RobotRevAmpedCS robotRevAmpedCS) {
        robot = robotRevAmpedCS;
    }
    @Override
    public void run() {

        while (running) {
            //green
            if(robot.pixelsInRobot){
                robot.leds[0].on();
            } else{
                robot.leds[0].off();
            }

            robot.leds[0].draw();

            try {
                sleep(200);
            } catch (InterruptedException e) {
                throw new RuntimeException(e);
            }
        }

    }
}