package revAmped.components.CommandScheduler.Old;

import java.util.ConcurrentModificationException;

public class TimeDelay extends DelayOld {

    private final long timeCondition;
    private final long startTime;

    /**
     * @param timeCondition in milliseconds
     * @param action the action to be completed
     */
    public TimeDelay(long timeCondition, Runnable action) {
        super(action, DelayMethod.time);
        this.timeCondition = timeCondition;
        this.startTime = System.currentTimeMillis();
    }

    public void update() throws ConcurrentModificationException {
        if (System.currentTimeMillis() - startTime > timeCondition && !completed) {
            action.run();
            completed = true;
        }
    }

    public long getRemainingTime() {
        return timeCondition - System.currentTimeMillis() + startTime;
    }
}
