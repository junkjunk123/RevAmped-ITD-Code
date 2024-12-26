package revAmped.components.CommandScheduler;

public class Scheduler {
    public final DelayManager delays;
    public final ActionManager actions;

    public Scheduler() {
        delays = new DelayManager();
        actions = new ActionManager();
    }

    public void clear() {
        delays.clear();
        actions.clear();
    }

    public void update() {
        delays.update();
    }
}
