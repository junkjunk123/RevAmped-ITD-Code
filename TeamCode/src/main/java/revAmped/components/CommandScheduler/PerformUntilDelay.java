package revAmped.components.CommandScheduler;

import java.util.function.BooleanSupplier;

public class PerformUntilDelay extends Delay{
    private final Runnable initialAction;

    public PerformUntilDelay(Runnable initialAction, BooleanSupplier condition, Runnable action) {
        super(condition, action);
        this.initialAction = initialAction;
    }

    public PerformUntilDelay(Runnable initialAction, double wait, Runnable action) {
        super(wait, action);
        this.initialAction = initialAction;
    }

    public Runnable getInitialAction() {
        return initialAction;
    }

    @Override
    public void update() {
        if (!isCompleted()) {
            if (getCondition().getAsBoolean()) {
                run();
            } else {
                initialAction.run();
            }
        }
    }
}
