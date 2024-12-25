package revAmped.components.CommandScheduler;
import java.util.Objects;
import java.util.function.BooleanSupplier;

public class Delay {
    private final Runnable action;
    private boolean completed;
    private final BooleanSupplier condition;

    public Delay(BooleanSupplier condition, Runnable action) {
        this.action = action;
        this.condition = condition;
    }

    /**
     * @param wait millis
     */
    public Delay(double wait, Runnable action) {
        long initialTime = System.currentTimeMillis();
        this.action = action;
        condition = () -> (System.currentTimeMillis() - initialTime) >= wait;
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

    public void update() {
        if (!completed) {
            if (condition.getAsBoolean()) {
                completed = true;
                action.run();
            }
        }
    }

    protected void update(Runnable orElse) {
        if (!completed) {
            if (condition.getAsBoolean()) {
                completed = true;
                action.run();
            } else {
                orElse.run();
            }
        }
    }

    @Override
    public boolean equals(Object o) {
        if (this == o) return true;
        if (!(o instanceof Delay)) return false;
        Delay delay2 = (Delay) o;
        return isCompleted() == delay2.isCompleted() && Objects.equals(getAction(), delay2.getAction()) && Objects.equals(getCondition(), delay2.getCondition());
    }

    @Override
    public int hashCode() {
        return Objects.hash(getAction(), isCompleted(), getCondition());
    }
}
