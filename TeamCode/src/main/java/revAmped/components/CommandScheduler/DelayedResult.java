package revAmped.components.CommandScheduler;
import android.util.Log;

import java.util.Optional;
import java.util.concurrent.Callable;
import java.util.function.Consumer;

public class DelayedResult<T> {
    private final Callable<T> supplier;
    private T val;

    public DelayedResult(Callable<T> supplier) {
        this.supplier = supplier;
    }

    public boolean isDone() {
        try {
            val = supplier.call();
            return val != null;
        } catch (Exception e) {
            throw new RuntimeException(e);
        }
    }

    public T get() {
        if (val == null) {
            try {
                val = supplier.call();
            } catch (Exception e) {
                Log.e("DelayedResult", "Error getting value", e);
                throw new RuntimeException(e);
            }
        }

        return val;
    }

    public T getAndThen(Runnable action) {
        if (val == null) {
            try {
                val = supplier.call();

                if (val != null) {
                    action.run();
                }
            } catch (Exception e) {
                Log.e("DelayedResult", "Error getting value", e);
                throw new RuntimeException(e);
            }
        }

        return val;
    }

    public Optional<T> getOptional() {
        try {
            return Optional.ofNullable(supplier.call());
        } catch (Exception e) {
            Log.e("DelayedResult", "Error getting optional value", e);
            return Optional.empty();
        }
    }

    public void set(Consumer<T> set) {
        set.accept(val);
    }

    public void setWhenPresent(Consumer<T> set) {
        Scheduler.getInstance().add(new Delay(this::isDone, () -> set.accept(val)));
    }

    public void andThen(Consumer<T> action) {
        Scheduler.getInstance().add(new Delay(this::isDone, () -> {
            try {
                action.accept(supplier.call());
            } catch (Exception e) {
                Log.e("DelayedResult", "Error executing action", e);
            }
        }));
    }
}
