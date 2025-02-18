package revAmped.components.CommandScheduler;

import java.util.function.BooleanSupplier;

public class CancelableDelay extends Delay {
    public BooleanSupplier canceler;
    private Runnable cancelationAction;

    /**
     * @param canceler Cancels the delay if this condition is true
     */
    public CancelableDelay(BooleanSupplier condition, Runnable action, BooleanSupplier canceler) {
        super(condition, action);
        this.canceler = canceler;
    }

    /**
     * @param canceler Cancels the delay if this condition is true
     */
    public CancelableDelay(double millis, Runnable action, BooleanSupplier canceler) {
        super(millis, action);
        this.canceler = canceler;
    }

    /**
     * @param activePeriod Cancels the delay if this time has passed
     */
    public CancelableDelay(BooleanSupplier condition, Runnable action, double activePeriod) {
        super(condition, action);
        final long initialTime = System.currentTimeMillis();
        canceler = () -> (System.currentTimeMillis() - initialTime) >= activePeriod;
    }

    public void setCancelationAction(Runnable action) {
        cancelationAction = action;
    }

    @Override
    public void update() {
        if (!completed) {
            if (canceler.getAsBoolean()) {
                completed = true;

                if (cancelationAction != null) {
                    cancelationAction.run();
                }
            }

            super.update();
        }
    }
}
