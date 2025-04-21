package org.firstinspires.ftc.teamcode.RevAmped2024.Tests;

import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;

/**
 * Created by zwang on 10/30/2017.
 */

public class ServoTestInfo {
    public HwServo2 servo;
    public int timeScale = 1;
    public float[] positions;

    /**
     * @param servo
     * @param positions servo positions other than the initial position
     */
    public ServoTestInfo(HwServo2 servo,
                         float... positions) {
        this.servo = servo;
        this.positions = positions;
    }

    /**
     * @param servo
     * @param positions servo positions other than the initial position
     */
    public ServoTestInfo(HwServo2 servo,
                          int timeScale,
                          float... positions) {
        this(servo, positions);
        this.timeScale = timeScale;
    }
}
