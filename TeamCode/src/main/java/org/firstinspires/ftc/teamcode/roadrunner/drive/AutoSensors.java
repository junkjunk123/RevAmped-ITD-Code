package org.firstinspires.ftc.teamcode.roadrunner.drive;

import revAmped.components.CenterStageRobot.Mechanisms.RobotRevAmpedCS;



public class AutoSensors implements Runnable {

    public RobotRevAmpedCS robot;
    public KalmanTrackingWheelLocalizer localizer;
    boolean running = true;
    public boolean collisiondetection = false;
    public boolean right_collision, left_collision, forward_collision, backward_collision;

    public AutoSensors(RobotRevAmpedCS robotRevAmpedCS, KalmanTrackingWheelLocalizer klocalizer) {
        robot = robotRevAmpedCS;
        localizer = klocalizer;
    }

    public static double backdistance, frontdistance, leftdistance, rightdistance;

    public enum UltrasonicCheckState {
        CHECK,
        CONFIRM_BLOCKED,
        WAIT,
        ALREADY_BLOCKED_IDLE
    }

    public UltrasonicCheckState ultrasonicCheckState = UltrasonicCheckState.CHECK;
    private long ultrasonicBlockedStart, startWaitTime;
    private long ultrasonicDebounce;
    private double blockeddistance;
    double blockedWaitTime = 3500;
    boolean blocked = false;
    boolean runneeded = false;
    public int collision_case = 0;

    public static double heading = 0;

    public static double distancex, distancey, distance1, distance2, distance3, distance4;

    double mindistance = 4;

    double rightmax = 0, rightmin = 0, rightavg = 0, rightsum = 0, rightcurrent = 0, rightcurrentcoverted = 0;

    @Override
    public void run() {

        if (localizer.right_sensor_x || localizer.right_sensor_y) {
            rightcurrent = robot.RightUltrasonicSensor.getVoltage();
            //get distance
            if (rightcurrent < 1.5 && rightcurrent > 0) {
                rightcurrentcoverted = robot.RightUltrasonicSensor.getVoltage() * 90.18697 - 13.25137;
            }
        } else {
            rightavg = 0;
            rightmax = 0;
            rightmin = 0;
            rightsum = 0;
            rightcurrent = 0;
            rightcurrentcoverted = 0;
        }

        if (localizer.left_sensor_x) {
            //get distance
        }

        if (localizer.back_sensor_x) {
            //get distance
//            backdistance = (robot.BackUltrasonicSensor.getVoltage() - 0.3385) / 0.0085 + 17;
        }

        if (localizer.front_sensor_x) {
            //get distance
        }

        if (collisiondetection) {
            //get distance

            double fdistance = frontdistance;
            double bdistance = backdistance;
            double ldistance = leftdistance;
            double rdistance = rightdistance;

            if (robot.RightUltrasonicSensor.getVoltage() < 1.5) {
                rightdistance = (robot.RightUltrasonicSensor.getVoltage() - 0.208) * 4 / 0.0365 + 6;
            }

//            backdistance = (robot.BackUltrasonicSensor.getVoltage() - 0.3385) / 0.0085 + 17;


            if ((frontdistance < fdistance && frontdistance < mindistance && forward_collision) || (backdistance < bdistance && backdistance < mindistance && backward_collision) ||
                    (leftdistance < ldistance && leftdistance < mindistance && left_collision) || (rightdistance < rdistance && rightdistance < mindistance && right_collision)) {
                if (((frontdistance < fdistance) && ((localizer.deltaEncoderLeft() + localizer.deltaEncoderRight()) > 0)) ||
                        ((backdistance < bdistance) && ((localizer.deltaEncoderLeft() + localizer.deltaEncoderRight()) < 0)) ||
                        ((rightdistance < rdistance) && (localizer.deltaEncoderFront() > 0)) ||
                        ((leftdistance < ldistance) && (localizer.deltaEncoderFront() < 0))) {
                    collision_case = 1;
                    blocked = true;
                } else if (frontdistance < fdistance || backdistance < bdistance) {
                    collision_case = 2;
                    //invert trajectory
                } else if (leftdistance < ldistance || rightdistance < rdistance) {
                    collision_case = 0;
                    //continue trajectory
                }
            } else {
                collision_case = 0;
            }

            if (collision_case == 1) {
                switch (ultrasonicCheckState) {
                    case CHECK:
                        if (blocked == true) { // we are blocked
                            ultrasonicBlockedStart = System.currentTimeMillis();
                            ultrasonicDebounce = System.currentTimeMillis();
                            ultrasonicCheckState = UltrasonicCheckState.CONFIRM_BLOCKED;
                            blocked = false;
                        }
                        break;
                    case CONFIRM_BLOCKED:
                        if (blocked = true) { // we are blocked
                            ultrasonicDebounce = System.currentTimeMillis();
                        }
                        if (System.currentTimeMillis() - ultrasonicDebounce > 150) { // if we detect that we are not blocked for 75 ms we assume false detection and go back
                            ultrasonicCheckState = UltrasonicCheckState.CHECK;
                        }
                        if (ultrasonicDebounce - ultrasonicBlockedStart > 125) { // we need to detect we are blocked for more than 100 ms with no breaks
                            startWaitTime = System.currentTimeMillis();
                            ultrasonicCheckState = UltrasonicCheckState.WAIT;
                        }
                        break;
                    case WAIT:
                        if (System.currentTimeMillis() - startWaitTime > blockedWaitTime) {
                            ultrasonicCheckState = UltrasonicCheckState.ALREADY_BLOCKED_IDLE;
                        }
                        if (blocked == true) { // we are blocked
                            ultrasonicDebounce = System.currentTimeMillis();
                        }
                        if (System.currentTimeMillis() - ultrasonicDebounce > 250) { // if we detect that we are not blocked for 250 ms we assume partner is gone and leave
                            ultrasonicCheckState = UltrasonicCheckState.ALREADY_BLOCKED_IDLE;
                        }
                        break;
                    case ALREADY_BLOCKED_IDLE:
                        break;
                }
            }
        }
    }
}
