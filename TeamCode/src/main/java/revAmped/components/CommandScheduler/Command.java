package revAmped.components.CommandScheduler;

public class Command implements RunnableTask {
    private boolean completed = false;
    private final Runnable runnable;

    public Command(Runnable runnable) {
        this.runnable = runnable;
    }

    @Override
    public void reset() {
        completed = false;
    }

    @Override
    public boolean update() {
        if (!completed) {
            runnable.run();
            completed = true;
        }

        return true;
    }

    @Override
    public boolean isCompleted() {
        return completed;
    }
}
