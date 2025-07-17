package revAmped.components.CommandScheduler;

import java.util.function.BooleanSupplier;

public final class Scheduler {
    private static Scheduler instance;
    public DelayManager delays;
    private static CommandBuilder commandBuilder;

    public Scheduler() {
        delays = new DelayManager();
        commandBuilder = new CommandBuilder(this);
        instance = this;
    }

    public static synchronized Scheduler getInstance() {
        if (instance == null) instance = new Scheduler();
        return instance;
    }

    public void clear() {
        delays.clear();
    }

    public void update() {
        delays.update();
    }

    public void add(Delay delay) {
        delays.add(delay);
    }

    public void addOptionalDelay(boolean runInstantly, Delay delay) {
        delays.addOptionalDelay(runInstantly, delay);
    }

    public static CommandBuilder commandBuilder() {
        return commandBuilder;
    }
}
