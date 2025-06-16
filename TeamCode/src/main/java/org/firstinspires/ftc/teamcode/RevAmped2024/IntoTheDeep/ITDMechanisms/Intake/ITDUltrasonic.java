package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwUltrasonicSensor;
import revAmped.components.MathUtil.LinearEquation;

public class ITDUltrasonic {
    private HwUltrasonicSensor left;
    private HwUltrasonicSensor right;
    private static double MAX_DIST_TO_SUB = 0;

    public double getDistance() {
        return (left.getDistance() + right.getDistance())/2;
    }

    public double getVariance() {
        return Math.abs(left.getDistance() - right.getDistance());
    }

    public boolean atSub() {
        return getDistance() < MAX_DIST_TO_SUB;
    }

    public void update() {
        left.update();
        right.update();
    }
}
