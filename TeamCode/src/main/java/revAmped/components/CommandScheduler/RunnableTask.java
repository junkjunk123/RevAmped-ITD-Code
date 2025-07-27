package revAmped.components.CommandScheduler;

public interface RunnableTask {
    void reset();
    boolean update();
    boolean isCompleted();
}
