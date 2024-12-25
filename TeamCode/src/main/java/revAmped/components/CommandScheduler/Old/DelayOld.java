package revAmped.components.CommandScheduler.Old;

import java.util.Objects;

import revAmped.components.Hardware.HwDevice;

public class DelayOld {
    protected Runnable action;
    protected boolean completed = false;

    public enum DelayMethod {
        time,
        slideMotor,
        voltageSensor,
        limitSwitch
    }

    private DelayMethod method;

    public DelayOld(Runnable action, DelayMethod delayMethod) {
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

    @Override
    public boolean equals(Object o) {
        if (this == o) return true;
        if (!(o instanceof DelayOld)) return false;
        DelayOld delay = (DelayOld) o;
        return isCompleted() == delay.isCompleted() && Objects.equals(action, delay.action) && method == delay.method;
    }

    @Override
    public int hashCode() {
        return Objects.hash(action, isCompleted(), method);
    }
}