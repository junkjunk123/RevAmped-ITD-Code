package org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors;

import com.qualcomm.robotcore.util.RobotLog;

import revAmped.components.Hardware.QwiicLEDStrip;


public class LedThread implements Runnable {

    public QwiicLEDStrip led;

    boolean[] states;

    private boolean ledYellowOn = false;
    private boolean ledRedOn = false;
    private boolean ledBlueOn = false;
    private boolean ledOff = false;
    private boolean ledGreenOn = false;
    private boolean ledMagentaOn = false;
    private boolean ledCyanOn = false;

    public LedThread(QwiicLEDStrip led, boolean[] states) {
        this.led = led;

        this.states = states;
    }

    @Override
    public void run() {
        boolean running = states[0];

        while (running) {
            boolean isSlow = states[1];
            boolean isPowerShot = states[2];
            boolean intakeReverse = states[3];
            boolean deflectorStateNormal = states[4];
            boolean deflectorStateOne = states[5];
            boolean deflectorStateTwo = states[6];
            boolean isSingleShot = states[7];

            if (isSlow && !ledYellowOn) {
                led.setColor(1, QwiicLEDStrip.Colors.YELLOW);
                ledYellowOn = true;
            } else if (!isSlow && ledYellowOn){
                led.setColor(1, QwiicLEDStrip.Colors.OFF);
                ledYellowOn = false;
            }

            if (isPowerShot && !ledRedOn) {
                led.setColor(3, QwiicLEDStrip.Colors.RED);
                ledRedOn = true;
            } else if (!isPowerShot && ledRedOn) {
                led.setColor(3, QwiicLEDStrip.Colors.OFF);
                ledRedOn = false;
            }

            if (intakeReverse && !ledBlueOn) {
                led.setColor(5, QwiicLEDStrip.Colors.BLUE);
                ledBlueOn = true;
            } else if (!intakeReverse && ledBlueOn) {
                led.setColor(5, QwiicLEDStrip.Colors.OFF);
                ledBlueOn = false;
            }

            if (deflectorStateNormal && !ledOff) {
                //asdf
                led.setColor(7, QwiicLEDStrip.Colors.OFF);
                ledOff = true;
                ledGreenOn = false;
                ledMagentaOn = false;
            } else if (deflectorStateOne && !ledGreenOn) {
                led.setColor(7, QwiicLEDStrip.Colors.GREEN);
                ledGreenOn = true;
                ledOff = false;
                ledMagentaOn = false;
            } else if (deflectorStateTwo && !ledMagentaOn){
                led.setColor(7,QwiicLEDStrip.Colors.MAGENTA);
                ledMagentaOn = true;
                ledGreenOn = false;
                ledOff = false;
            }

            if (isSingleShot && !ledCyanOn) {
                led.setColor(9, QwiicLEDStrip.Colors.CYAN);
                ledCyanOn = true;
            } else if (!isSingleShot && ledCyanOn) {
                led.setColor(9, QwiicLEDStrip.Colors.OFF);
                ledCyanOn = false;
            }


            running = states[0];
            RobotLog.vv("Booleans", "running=%b, slowmode=%b, powershot=%b, reverseintake=%b", running, isSlow, isPowerShot, intakeReverse);
        }

    }


}
