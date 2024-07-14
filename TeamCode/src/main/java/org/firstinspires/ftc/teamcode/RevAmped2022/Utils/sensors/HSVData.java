package org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors;

import java.util.Arrays;

public class HSVData {
    private static double hsv1;
    private static double hsv2;
    private static double hsv3;
    public static String POSITION;
    public static double getHsv1() {
        return hsv1;
    }
    public static double getHsv2() {
        return hsv2;
    }
    public static double getHsv3() {
        return hsv3;
    }

    public static void setHsv1(double value) {
        hsv1 = value;
    }
    public static void setHsv2(double value) {
        hsv2 = value;
    }
    public static void setHsv3(double value) {
        hsv3 = value;
    }

    public static String maxHSV() {
        double[] hsvVals = {hsv1, hsv2, hsv3};

        Arrays.sort(hsvVals);

        if (hsvVals[2] == hsv1) {
            POSITION = "LEFT";
        } else if (hsvVals[2] == hsv2) {
            POSITION = "MIDDLE";
        } else {
            POSITION = "RIGHT";
        }

        return POSITION;
    }

}
