package revAmped.components.CommandScheduler;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

public class DelayedSupplier<T> {
    private T value;
    private Delay delay;

    public DelayedSupplier(BooleanSupplier delay, Supplier<T> supplier) {
        value = null;
        this.delay = new Delay(delay, () -> {
            value = supplier.get();
        });
    }

    public DelayedSupplier(double delay, Supplier<T> supplier) {
        value = null;
        this.delay = new Delay(delay, () -> {
            value = supplier.get();
        });
    }

    public DelayedSupplier<T> setCancelation(BooleanSupplier canceler) {
        if (delay != null) {
            delay.setCancellation(canceler);
        }
        return this;
    }

    public DelayedSupplier<T> setCancelation(double activePeriod) {
        if (delay != null) {
            delay.setCancellation(activePeriod);
        }
        return this;
    }

    public DelayedSupplier<T> setMaxTime(double maxTime) {
        if (delay != null) {
            delay.setMaxTimeToRun(maxTime);
        }
        return this;
    }

    public DelayedResult<T> get() {
        Scheduler.getInstance().add(delay);
        return new DelayedResult<>(() -> value);
    }

    public DelayedResult<T> get(ArtificialThread<?> thread) {
        thread.stop();
        Scheduler.getInstance().add(new Delay(() -> value != null, thread::start));
        return get();
    }
}
