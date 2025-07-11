package revAmped.components.CommandScheduler;

public class FiniteRunAction {
    private int runCount = 0;
    private int totalRunCount;
    private Runnable runnable;

    public FiniteRunAction(Runnable runnable, int totalRunCount) {
        this.totalRunCount = totalRunCount;
        this.runnable = runnable;
    }

    public void run() {
        if (runCount < totalRunCount) {
            runnable.run();
            runCount++;
        }
    }

    public boolean isDone() {
        return runCount >= totalRunCount;
    }
}
