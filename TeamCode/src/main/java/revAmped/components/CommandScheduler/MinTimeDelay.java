package revAmped.components.CommandScheduler;

import java.util.function.BooleanSupplier;

public class MinTimeDelay extends Delay{
    private double millis = 0;
    private long startTime = 0;

    /**
     * If the set amount of time is not finished, it does not run the delay
     */
    public MinTimeDelay(double millis, BooleanSupplier condition, Runnable action) {
        super(condition, action);
        this.millis = millis;
        startTime = System.currentTimeMillis();
    }

    @Override
    public void update() {
        if (!isCompleted()) {
            if (getCondition().getAsBoolean() && (System.currentTimeMillis() - startTime) < millis) {
                run();
            }
        }
    }
}
