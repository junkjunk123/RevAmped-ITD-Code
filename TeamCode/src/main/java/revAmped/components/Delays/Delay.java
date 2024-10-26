package revAmped.components.Delays;

import revAmped.components.Hardware.HwDevice;

public class Delay {
    protected Runnable action;
    protected boolean completed = false;

    public enum DelayMethod {
        time,
        slideMotor,
        voltageSensor,
        limitSwitch
    }

    private DelayMethod method;

    public Delay(Runnable action, DelayMethod delayMethod) {
        this.action = action;
        method = delayMethod;
    }

    public DelayMethod getDelayMethod() {
        return method;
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
            action.run();
        }
    }

    public long getRemainingTime() {return 0;}

    public HwDevice getSensor(){return null;}
}