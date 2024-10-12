package revAmped.components.Delays;

public class TimeDelay extends Delay{

    private final long timeCondition;
    private final long startTime;

    public TimeDelay(long timeCondition, Runnable action) {
        super(action, DelayMethod.time);
        this.timeCondition = timeCondition;
        this.startTime = System.currentTimeMillis();
    }

    public void update() {
        if (System.currentTimeMillis() - startTime > timeCondition && !completed) {
            action.run();
            completed = true;
        }
    }

    public long getRemainingTime() {
        return timeCondition - System.currentTimeMillis() + startTime;
    }
}
