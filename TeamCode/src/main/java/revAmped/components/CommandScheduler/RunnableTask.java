package revAmped.components.CommandScheduler;

public interface RunnableTask {
    void reset();
    void update();
    boolean isCompleted();
}
