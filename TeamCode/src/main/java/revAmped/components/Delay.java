package revAmped.components;

import com.qualcomm.robotcore.hardware.AnalogInput;

public class Delay {
    private long timeCondition = 0;
    private Runnable action;
    private long startTime = 0;
    private HwMotor slideMotor;
    private int threshold;
    private double thresholdValue;
    private boolean greater;
    private AnalogInput voltageSensor;
    private HwSwitch limitSwitch;
    private boolean wantTrue;

    private boolean completed = false;

    public enum delayMethod {
        time,
        slideMotor,
        voltageSensor,
        limitSwitch
    }

    private delayMethod method;

    /**
     * @param timeCondition milliseconds such that action performed after milliseconds elapsed
     * @param action the action we want to perform
     */

    public Delay(long timeCondition, Runnable action) {
        this.timeCondition = timeCondition;
        this.action = action;
        startTime = System.currentTimeMillis();
        method = delayMethod.time;
    }

    /**
     * @param slideMotor the slide motor
     * @param threshold the encoder value we are targetting
     * @param greater do we want greater than the target to execute the action - else false if we want it less than the target
     * @param action the action we want performed
     */

    public Delay(HwMotor slideMotor, int threshold, boolean greater, Runnable action) {
        this.slideMotor = slideMotor;
        this.threshold = threshold;
        this.greater = greater;
        this.action = action;
        method = delayMethod.slideMotor;
    }

    /**
     * @param voltageSensor the voltage sensor
     * @param thresholdValue the target
     * @param greater do we want greater or less than target
     * @param action the action we want performed
     */

    public Delay(AnalogInput voltageSensor, double thresholdValue, boolean greater, Runnable action) {
        this.voltageSensor = voltageSensor;
        this.thresholdValue = thresholdValue;
        this.greater = greater;
        this.action = action;
        method = delayMethod.voltageSensor;
    }

    /**
     * @param limitSwitch the limit switch
     * @param wantTrue do we want it to read true or false in order to perform the action
     * @param action the action we want performed
     */

    public Delay(HwSwitch limitSwitch, boolean wantTrue, Runnable action) {
        this.limitSwitch = limitSwitch;
        this.wantTrue = wantTrue;
        this.action = action;
    }

    public delayMethod getDelayMethod() {
        if (method == delayMethod.time) {
            return delayMethod.time;
        } else if (method == delayMethod.voltageSensor) {
            return delayMethod.voltageSensor;
        } else if (method == delayMethod.limitSwitch) {
            return delayMethod.limitSwitch;
        } else if (method == delayMethod.slideMotor) {
            return delayMethod.slideMotor;
        } else {
            return delayMethod.time;
        }
    }

    public boolean isCompleted() {
        return completed;
    }

    public void run() {
        action.run();
        completed = true;
    }

    public void update() {
        if (!completed) {
            if (method == delayMethod.time) {
                if (System.currentTimeMillis() - startTime > timeCondition) {
                    action.run();
                    completed = true;
                }
            } else if (method == delayMethod.limitSwitch) {
                if (limitSwitch.isTouch() == wantTrue) {
                    action.run();
                    completed = true;
                }
            } else if (method == delayMethod.slideMotor) {
                if (slideMotor.getCurrentPosition() > threshold == greater) {
                    action.run();
                    completed = true;
                }
            } else if (method == delayMethod.voltageSensor) {
                if (voltageSensor.getVoltage() > thresholdValue == greater) {
                    action.run();
                    completed = true;
                }
            }
        }
    }
}