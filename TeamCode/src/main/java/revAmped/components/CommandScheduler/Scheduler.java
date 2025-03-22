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

    public void add(Delay delay) {
        delays.add(delay);
    }

    public void run(String identifier, Runnable action, int count) {
        actions.run(identifier, action, count);
    }

    public void run(Action action) {
        actions.run(action);
    }

    public void run(String identifier, Runnable action) {
        actions.run(identifier, action);
    }
}
