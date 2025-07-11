package revAmped.components.CommandScheduler;

import java.util.function.BooleanSupplier;

public class Scheduler {
    public final DelayManager delays;
    private static CommandBuilder commandBuilder;

    public Scheduler() {
        delays = new DelayManager();
        commandBuilder = new CommandBuilder(this);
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
