package org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors;

import android.os.SystemClock;

import com.qualcomm.hardware.kauailabs.NavxMicroNavigationSensor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;

public class UpdateS4TEncoderPosition implements Runnable {
    //Odometry wheels
    private DcMotorEx encoderYR, encoderYL, encoderX;
    private NavxMicroNavigationSensor navx_device;

    //Thead run condition
    private boolean isRunning = true;

    //Position variables used for storage and calculations
    //raw x and y encoder values
    private float xRaw = 0, yLraw = 0, yRraw = 0, yRaw = 0;
    //current, past encoder values
    private float currYRInch, currYLInch, currXInch;
    private float pastYRInch, pastYLInch, pastXInch;
    //heading variables
    private float currH = 0;
    //difference variables
    private float yRChangeInInch, yLChangeInInch = 0;
    private float xChangeInInch, yChangeInInch = 0;
    //calculated global variables
    private float x = 0, y = 0;

    //Sleep time interval (milliseconds) for the position update thread
    private int threadSleepDelay;
    private long lastReadTime = 0;
    private final static float MAXIMUM_SPEED_INCH_PER_MILLI = 0.06f;
    //private final static float TICK_PER_INCH = 239;
    private final static float TICK_PER_INCH = 232.6f;
    private final float S4T_TICK_PER_INCH = 239f;

    //private TestingEncoder testingEncoder = new TestingEncoder();

    public UpdateS4TEncoderPosition(DcMotorEx encoderYL, DcMotorEx encoderYR, DcMotorEx encoderX, NavxMicroNavigationSensor navx_device,
                                    int threadSleepDelay) {

        this.encoderYL = encoderYL;
        this.encoderYR = encoderYR;
        this.encoderX = encoderX;
        this.navx_device = navx_device;
        this.navx_device.resetDeviceConfigurationForOpMode();

        this.pastXInch = (float) encoderX.getCurrentPosition() / TICK_PER_INCH;
        this.pastYLInch = (float) encoderYL.getCurrentPosition() / TICK_PER_INCH;
        this.pastYRInch = (float) encoderYR.getCurrentPosition() / TICK_PER_INCH;

        this.currXInch = pastXInch;
        this.currYLInch = pastYLInch;
        this.currYRInch = pastYRInch;

        this.threadSleepDelay = threadSleepDelay;
        this.lastReadTime = SystemClock.elapsedRealtime();
    }

    /**
     * Runs the thread
     */
    @Override
    public void run() {
        while (isRunning) {
            long readTime = SystemClock.elapsedRealtime();
            calculateTotalXY(readTime);
            long afterReadTime = SystemClock.elapsedRealtime();

            if (threadSleepDelay - (afterReadTime - readTime) > 10) {
                try {
                    Thread.sleep(threadSleepDelay - (afterReadTime - readTime));
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }
            }
        }
    }

    /**
     * Stops the position update thread
     */
    public void stop() {
        isRunning = false;
    }

    private void calculateTotalXY(long elapsedRealtime) {
        currYRInch = (float) encoderYR.getCurrentPosition() / TICK_PER_INCH;
        currYLInch = (float) encoderYL.getCurrentPosition() / TICK_PER_INCH;
        currXInch = (float) encoderX.getCurrentPosition() / TICK_PER_INCH;
        Orientation angles = navx_device.getAngularOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.RADIANS);
        currH = angles.firstAngle;
        yLChangeInInch = currYLInch - pastYLInch;
        yRChangeInInch = currYRInch - pastYRInch;
        yChangeInInch = (yLChangeInInch + yRChangeInInch) / 2;
        xChangeInInch = (currXInch - pastXInch);
        //get xraw and yraw
        xRaw += xChangeInInch;
        yLraw += yLChangeInInch;
        yRraw += yRChangeInInch;
        yRaw += yChangeInInch;
        //rotational matrix
        x += Math.cos(currH) * xChangeInInch - Math.sin(currH) * yChangeInInch;
        y += Math.sin(currH) * xChangeInInch + Math.cos(currH) * yChangeInInch;

        pastYRInch = currYRInch;
        pastYLInch = currYLInch;
        pastXInch = currXInch;
        lastReadTime = elapsedRealtime;

    }

    public void reset() {
        xRaw = 0;
        yLraw = 0;
        yRraw = 0;
        yRaw = 0;
        //current, past encoder values
        pastYRInch = (float) encoderYR.getCurrentPosition() / TICK_PER_INCH;
        pastYLInch = (float) encoderYL.getCurrentPosition() / TICK_PER_INCH;
        pastXInch = (float) encoderX.getCurrentPosition() / TICK_PER_INCH;

        currYRInch = pastYRInch;
        currYLInch = pastYLInch;
        currXInch =  pastXInch;
        //heading variables
        currH = 0;

        //difference variables
        yRChangeInInch = 0;
        yLChangeInInch = 0;
        xChangeInInch = 0;
        yChangeInInch = 0;
        //private float yLTotalChangeInch, yRTotalChangeInch = 0, xTotalChangeInch = 0;
        //calculated global variables
        x = 0;
        y = 0;

    }

    public float getXTotal() {
        return x;
    }

    public float getYTotal() {
        return y;
    }

    public float getTotalHeading() {
        return currH;
    }

    public float getXRaw() {
        return xRaw;
    }

    public float getYLraw() {
        return yLraw;
    }

    public float getYRraw() {
        return yRraw;
    }

    public float getYRaw() {
        return yRaw;
    }

    public float getHeadingDegrees() {
        Orientation angles = navx_device.getAngularOrientation(AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);
        return angles.firstAngle;
    }

    public void setIsRunning(boolean isRunning) {
        this.isRunning = isRunning;
    }
}