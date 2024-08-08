package revAmped.components;

public class Delay {
    private long timeCondition = 0;
    private Runnable action;
    private long startTime = 0;

    /**
     * @param timeCondition milliseconds such that action performed after milliseconds elapsed
     * @param action the action we want to perform
     */

    public Delay(long timeCondition, Runnable action) {
        this.timeCondition = timeCondition;
        this.action = action;
        startTime = System.currentTimeMillis();
    }

    public void update() {
        if (System.currentTimeMillis() - startTime > timeCondition) {
            action.run();
        }
    }
}