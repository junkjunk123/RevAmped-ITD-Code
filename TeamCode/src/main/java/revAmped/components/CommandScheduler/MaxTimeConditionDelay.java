package revAmped.components.CommandScheduler;

import java.util.function.BooleanSupplier;


public class MaxTimeConditionDelay extends Delay {
    private long initialTime = 0;
    private double millis = 0;

    /**
     * Runs the delay if either the time condition or the boolean condition is satisfied
     */

    public MaxTimeConditionDelay(double millis, BooleanSupplier condition, Runnable action) {
        super(condition, action);
        initialTime = System.currentTimeMillis();
        this.millis = millis;
    }

    @Override
    public void update() {
        if (!isCompleted()) {
            if (getCondition().getAsBoolean() || (Math.abs(System.currentTimeMillis() - initialTime) < millis)) {
                 run();
            }
        }
    }
}

