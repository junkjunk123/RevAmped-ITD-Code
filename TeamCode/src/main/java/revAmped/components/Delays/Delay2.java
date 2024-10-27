package revAmped.components.Delays;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.Set;

public class Delay2 {
    private Runnable action;
    private boolean completed;
    private BooleanSupplier condition;

    public Delay2 (BooleanSupplier condition, Runnable action) {
        this.action = action;
        this.condition = condition;
    }

    /**
     * @param wait millis
     */
    public Delay2 (double wait, Runnable action) {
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

    @Override
    public boolean equals(Object o) {
        if (this == o) return true;
        if (!(o instanceof Delay2)) return false;
        Delay2 delay2 = (Delay2) o;
        return isCompleted() == delay2.isCompleted() && Objects.equals(getAction(), delay2.getAction()) && Objects.equals(getCondition(), delay2.getCondition());
    }

    @Override
    public int hashCode() {
        return Objects.hash(getAction(), isCompleted(), getCondition());
    }
}
