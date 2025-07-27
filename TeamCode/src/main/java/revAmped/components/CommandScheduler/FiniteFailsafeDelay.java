package revAmped.components.CommandScheduler;
import java.util.ArrayList;
import java.util.Collection;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Function;

public class FiniteFailsafeDelay extends Delay {
    public ArrayList<Failsafe> failsafes = new ArrayList<>();

    public static class Failsafe {
        public final Function<Integer, BooleanSupplier> condition;
        public final Function<Integer, Consumer<Runnable>> action;
        private BooleanSupplier curCondition;
        private Consumer<Runnable> curAction;
        public final Runnable andThen;
        private boolean active = true;
        public final int times;
        public int currentCount = 0;

        public Failsafe(Function<Integer, BooleanSupplier> condition, Function<Integer, Consumer<Runnable>> action, int times, Runnable andThen) {
            this.condition = condition;
            this.action = action;
            this.andThen = andThen;
            this.times = times;
            reset();
        }

        public void reset() {
            curCondition = condition.apply(currentCount);
            curAction = action.apply(currentCount);
            active = true;
        }

        public void retry() {
            if (currentCount < times) {
                active = false;
                curAction.accept(this::reset);
                currentCount++;
            }

            if (currentCount >= times && andThen != null) {
                andThen.run();
            }
        }

        public boolean completed() {
            return currentCount >= times;
        }

        public boolean update() {
            if (!active) return completed();

            if (curCondition.getAsBoolean()) {
                retry();
            }

            return completed();
        }
    }

    public FiniteFailsafeDelay(BooleanSupplier condition, Runnable action) {
        super(condition, action);
    }

    public FiniteFailsafeDelay(double wait, Runnable action) {
        super(wait, action);
    }

    public FiniteFailsafeDelay setFailsafe(BooleanSupplier failsafeCondition, Consumer<Runnable> retry, int times, Runnable andThen) {
        failsafes.add(new Failsafe(i -> failsafeCondition, i -> retry, times, andThen));
        return this;
    }

    public FiniteFailsafeDelay setFailsafe(Collection<Failsafe> failsafes) {
        this.failsafes.addAll(failsafes);
        return this;
    }

    public FiniteFailsafeDelay setFailsafe(double millis, Consumer<Runnable> retry, int times, Runnable andThen) {
        return setFailsafe(new TimerCondition(millis), retry, times, andThen);
    }

    public FiniteFailsafeDelay setFailsafe(Function<Integer, Double> millis, Consumer<Runnable> retry, int times, Runnable andThen) {
        failsafes.add(new Failsafe(i -> new TimerCondition(millis.apply(i)), i -> retry, times, andThen));
        return this;
    }

    public FiniteFailsafeDelay setFailsafe(Function<Integer, Double> millis, Function<Integer, Consumer<Runnable>> retry, int times, Runnable andThen) {
        failsafes.add(new Failsafe(i -> new TimerCondition(millis.apply(i)), retry, times, andThen));
        return this;
    }

    @Override
    public boolean update() {
        failsafes.removeIf(Failsafe::update);
        return super.update();
    }
}
