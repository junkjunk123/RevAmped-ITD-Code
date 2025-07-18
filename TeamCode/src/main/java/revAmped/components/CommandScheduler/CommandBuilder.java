package revAmped.components.CommandScheduler;

import java.util.ArrayList;
import java.util.function.BooleanSupplier;

public class CommandBuilder {
    private Scheduler scheduler;

    public CommandBuilder(Scheduler scheduler) {
        this.scheduler = scheduler;
    }

    public interface RunnableComponent {

    }

    public interface ConditionalComponent extends RunnableComponent {

    }

    @FunctionalInterface
    public interface Action extends RunnableComponent, Runnable {
        void run();
    }

    @FunctionalInterface
    public interface Condition extends RunnableComponent, BooleanSupplier, ConditionalComponent {
        boolean getAsBoolean();
    }

    @FunctionalInterface
    public interface MillisAmount extends RunnableComponent, ConditionalComponent {
        double getMillis();
    }

    public interface Modifier extends RunnableComponent {

    }

    public interface Canceler extends RunnableComponent, Modifier {
        ConditionalComponent cancelCondition();
        default Runnable orElse() {
            return () -> {};
        }
    }

    public interface MaxTimeModifier extends RunnableComponent, Modifier {
        MillisAmount maxTime();
    }

    private ArrayList<RunnableComponent> components = new ArrayList<>();

    public CommandBuilder addNode(Action action) {
       components.add(action);
       return this;
    }

    public CommandBuilder waitMillis(double millis) {
        components.add((MillisAmount) () -> millis);
        return this;
    }

    public CommandBuilder waitMillis(boolean add, double millis) {
        if (add) components.add((MillisAmount) () -> millis);
        return this;
    }

    public CommandBuilder waitUntil(Condition condition) {
        components.add(condition);
        return this;
    }

    public CommandBuilder waitUntil(boolean add, Condition condition) {
        if (add) components.add(condition);
        return this;
    }

    public CommandBuilder setCancelation(double millis) {
        components.add((Canceler) () -> (MillisAmount) () -> millis);
        return this;
    }

    public CommandBuilder setMaxTimeToRun(double millis) {
        components.add((MaxTimeModifier) () -> (MillisAmount) () -> millis);
        return this;
    }

    public CommandBuilder setCancelation(double millis, Runnable action) {
        components.add(new Canceler() {
            @Override
            public ConditionalComponent cancelCondition() {
                return (MillisAmount) () -> millis;
            }

            @Override
            public Runnable orElse() {
                return action;
            }
        });

        return this;
    }

    public CommandBuilder setCancelation(Condition condition) {
        components.add((Canceler) () -> condition);
        return this;
    }

    public CommandBuilder setCancelation(Condition condition, Runnable action) {
        components.add(new Canceler() {
            @Override
            public ConditionalComponent cancelCondition() {
                return condition;
            }

            @Override
            public Runnable orElse() {
                return action;
            }
        });

        return this;
    }

    public Runnable build() {
        Runnable result = () -> {};
        Runnable current = () -> {};
        ConditionalComponent currentCondition = null;
        for (int i = 0; i < components.size(); i++) {
            RunnableComponent component = components.get(i);

            if (i == components.size() - 1) {
                if (component instanceof Action) {
                    Runnable finalCurrent = current;
                    current = () -> {
                        finalCurrent.run();
                        ((Action) component).run();
                    };
                }

                result = updateResult(result, current, currentCondition);
                current = () -> {};
            } else if (component instanceof Action) {
                Runnable finalCurrent = current;
                current = () -> {
                    finalCurrent.run();
                    ((Action) component).run();
                };
            } else if (component instanceof ConditionalComponent) {
                result = updateResult(result, current, currentCondition);
                current = () -> {};
                currentCondition = (ConditionalComponent) component;
            } else if (component instanceof Modifier) {

            }
        }

        components = new ArrayList<>();
        return result;
    }

    private Runnable updateResult(Runnable result, Runnable current, ConditionalComponent currentCondition) {
        if (currentCondition == null) {
            Runnable finalResult = result;
            result = () -> {
                finalResult.run();
                current.run();
            };
        } else {
            Runnable finalResult1 = result;
            result = () -> {
                finalResult1.run();

                if (currentCondition instanceof Condition) {
                    scheduler.add(new Delay(((Condition) currentCondition), current));
                } else if (currentCondition instanceof MillisAmount) {
                    scheduler.add(new Delay(((MillisAmount) currentCondition).getMillis(), current));
                }
            };
        }

        return result;
    }

    private Runnable updateResult(Runnable result, Runnable current, ConditionalComponent currentCondition, Modifier modifier) {
        if (currentCondition == null) {
            Runnable finalResult = result;
            result = () -> {
                finalResult.run();
                current.run();
            };
        } else {
            Runnable finalResult1 = result;
            result = () -> {
                finalResult1.run();

                if (currentCondition instanceof Condition) {
                    scheduler.add(combine(new Delay(((Condition) currentCondition), current), modifier));
                } else if (currentCondition instanceof MillisAmount) {
                    scheduler.add(combine(new Delay(((MillisAmount) currentCondition).getMillis(), current),modifier));
                }
            };
        }

        return result;
    }

    private Delay combine(Delay delay, Modifier modifier) {
        if (modifier instanceof MaxTimeModifier) {
            return combine(delay, (MaxTimeModifier) modifier);
        } else if (modifier instanceof Canceler) {
            return combine(delay, (Canceler) modifier);
        }

        return delay;
    }

    private Delay combine(Delay delay, MaxTimeModifier modifier) {
        return delay.setMaxTimeToRun(modifier.maxTime().getMillis());
    }

    private Delay combine(Delay delay, Canceler canceler) {
        ConditionalComponent cancelCondition = canceler.cancelCondition();

        if (cancelCondition instanceof Condition) {
            delay.setCancelation((Condition) cancelCondition, canceler.orElse());
        } else if (cancelCondition instanceof MillisAmount) {
            delay.setCancelation(((MillisAmount) cancelCondition).getMillis(), canceler.orElse());
        }

        return delay;
    }
}
