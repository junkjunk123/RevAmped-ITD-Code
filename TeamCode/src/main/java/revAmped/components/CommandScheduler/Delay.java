package revAmped.components.CommandScheduler;
import java.util.ArrayList;
import java.util.Objects;
import java.util.function.BooleanSupplier;

import revAmped.components.MathUtil.MathUtil;

public class Delay implements RunnableTask {
    private final Runnable action;
    protected boolean completed;
    private final BooleanSupplier condition;
    private ArrayList<Cancellation> cancelers = new ArrayList<>();

    private record Cancellation(BooleanSupplier condition, Runnable cancellationAction) {}

    public static class TimerCondition implements BooleanSupplier{
        private final double millis;
        private long initialTime;

        public TimerCondition(double millis) {
            this.millis = millis;
            this.initialTime = MathUtil.millisTime();
        }

        @Override
        public boolean getAsBoolean() {
            return (MathUtil.millisTime() - initialTime) >= millis;
        }

        public void reset() {
            initialTime = MathUtil.millisTime();
        }
    }

    public Delay(BooleanSupplier condition, Runnable action) {
        this.action = action;
        this.condition = condition;
    }

    /**
     * @param wait millis
     */
    public Delay(double wait, Runnable action) {
        this.action = action;
        condition = new TimerCondition(wait);
    }

    public Delay setCancellation(BooleanSupplier canceler) {
        cancelers.add(new Cancellation(canceler, () -> {}));
        return this;
    }

    public Delay setCancellation(double activePeriod) {
        setCancellation(new TimerCondition(activePeriod));
        return this;
    }

    public Delay setCancellation(double activePeriod, Runnable cancelationAction) {
        setCancellation(new TimerCondition(activePeriod), cancelationAction);
        return this;
    }

    public Delay setCancellation(BooleanSupplier canceler, Runnable cancelationAction) {
        cancelers.add(new Cancellation(canceler, cancelationAction));
        return this;
    }

    public Delay setMaxTimeToRun(double millis) {
        return setCancellation(millis, action);
    }

    public BooleanSupplier getCondition() {
        return condition;
    }

    public Runnable getAction() {
        return action;
    }

    public boolean isCompleted() {
        return completed;
    }

    public void run() {
        completed = true;
        action.run();
    }

    public void reset() {
        completed = false;

        if (condition instanceof TimerCondition timerCondition) {
            timerCondition.reset();
        }

        for (Cancellation canceler : cancelers) {
            if (canceler.condition() instanceof TimerCondition timerCondition) {
                timerCondition.reset();
            }
        }
    }

    public boolean update() {
        if (!completed) {
            for (Cancellation canceler : cancelers) {
                if (canceler.condition().getAsBoolean()) {
                    completed = true;
                    canceler.cancellationAction().run();
                    return isCompleted();
                }
            }

            if (condition.getAsBoolean()) {
                completed = true;
                action.run();
            }
        }

        return isCompleted();
    }

    public boolean isTimeDelay() {
        return condition instanceof TimerCondition;
    }

    public boolean isConditionDelay() {
        return !isTimeDelay();
    }

    @Override
    public boolean equals(Object o) {
        if (this == o) return true;
        if (!(o instanceof Delay delay2)) return false;
        return isCompleted() == delay2.isCompleted() && Objects.equals(getAction(), delay2.getAction()) && Objects.equals(getCondition(), delay2.getCondition());
    }

    @Override
    public int hashCode() {
        return Objects.hash(getAction(), getCondition());
    }
}
