package revAmped.components.Architecture;
import java.util.List;
import java.util.function.Consumer;
import revAmped.components.CommandScheduler.Delay;
import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.MathUtil.FiniteFieldVector;
import revAmped.components.MathUtil.MathUtil;
import revAmped.components.MathUtil.Matrix;

public class TeleOpStateHandler<T extends Enum<T> & TeleOpStateHandler.State> {
    private GraphElement currentGraphElement;
    private Matrix adjMatrix;
    private final Class<T> enumClass;
    private final Scheduler scheduler;
    private TransitionOperator next = null;
    private boolean force = false;

    public interface GraphElement {
        State getCurrentState();
    }

    public interface State extends GraphElement {
        List<? extends Enum<?>> componentStates();
        default Enum<?> getComponentState(int i) {
            return componentStates().get(i);
        }
        FiniteFieldVector<FiniteFieldVector.BinaryVector> getTransitionVector();

        @Override
        default State getCurrentState() {
            return this;
        }
    }

    private record Transition(State current, State next, TransitionOperator transitionCommand) implements GraphElement {
        @Override
        public State getCurrentState() {
            return current;
        }

        public boolean isComplete() {
            return transitionCommand.isComplete();
        }

        public boolean isAborted() {
            return transitionCommand.aborted();
        }

        public boolean isRunning() {
            return !isAborted() && !isComplete();
        }
    }

    @FunctionalInterface
    public interface TransitionCommand {
        void run(Consumer<Boolean> setComplete);
        default double timeout() {return -1;}

        static TransitionCommand withTimeout(Consumer<Consumer<Boolean>> action, double timeout) {
            return new TransitionCommand() {
                @Override
                public void run(Consumer<Boolean> setComplete) {
                    action.accept(setComplete);
                }

                @Override
                public double timeout() {
                    return timeout;
                }
            };
        }

       static TransitionCommand fromDelayChain(String chainIdentifier) {
            return setComplete -> {
                Scheduler.getInstance().run(chainIdentifier);
                Scheduler.getInstance().whenFinished(chainIdentifier, () -> setComplete.accept(true));
            };
        }

        static TransitionCommand fromRunnable(Runnable action) {
            return setComplete -> {
                action.run();
                setComplete.accept(true);
            };
        }
    }

    public static class TransitionOperator {
        private final TransitionCommand transition;
        public Boolean complete = false;
        private final Consumer<Boolean> setComplete = done -> {
            if (done == null || complete) return;
            complete = done;
        };

        public TransitionOperator(TransitionCommand transition) {
            this.transition = transition;
        }

        public void run() {
            if (transition.timeout() > 0) {
                Scheduler.getInstance().add(new Delay(transition.timeout(), () -> setComplete.accept(null)));
            }

            transition.run(setComplete);
        }

        public boolean isComplete() {
            return complete != null && complete;
        }

        public boolean aborted() {
            return !Boolean.FALSE.equals(complete) && complete == null;
        }

        public boolean isRunning() {
            return !aborted() && !isComplete();
        }

        public void setAborted() {
            setComplete.accept(null);
        }

        public void setComplete() {
            setComplete.accept(true);
        }
    }

    public Matrix getAdjMatrix() {
        return adjMatrix;
    }

    private void buildAdjMatrix() {
        T[] states = enumClass.getEnumConstants();
        double[][] entries = new double[states.length][states.length];

        for (int i = 0; i < states.length; i++) {
            entries[i] = states[i].getTransitionVector().values();
        }

        adjMatrix = new Matrix(entries);
    }

    public TeleOpStateHandler(T initialState, Scheduler scheduler) {
        this.currentGraphElement = initialState;
        this.enumClass = initialState.getDeclaringClass();
        this.scheduler = scheduler;
        buildAdjMatrix();
    }

    public void setTransition(int row, int col, boolean transition) {
        adjMatrix.set(row, col, MathUtil.booleanToBinaryInt(transition));
    }

    public boolean evaluate(T current, T next) {
        return adjMatrix.get(current.ordinal(), next.ordinal()) == 1;
    }

    public void setCurrentState(T currentState) {
        this.currentGraphElement = currentState;
    }

    public void runTransition(TransitionCommand command, T nextState, Integer timeout, boolean force) {
        TransitionOperator transitionOperator = new TransitionOperator(command);
        T currentState = currentState();

        if ((force || currentGraphElement instanceof State) && evaluate(currentState, nextState)) {
            run(transitionOperator, nextState, timeout, currentState);
        } else if (next == null && currentGraphElement instanceof Transition transition) {
            State state = transition.next();
            if (!enumClass.isInstance(state)) {
                throw new IllegalStateException("Current state is not of expected enum type.");
            }
            T pendingNext = enumClass.cast(state);
            if (evaluate(pendingNext, nextState)) {
                next = transitionOperator;
                scheduler.add(new Delay(() -> currentGraphElement instanceof State, () -> {
                    run(transitionOperator, nextState, timeout, currentState);
                    next = null;
                }).setCancellation(transitionOperator::aborted, () -> retry(command, nextState, timeout, force)));
            }
        }
    }

    private void retry(TransitionCommand command, T nextState, Integer timeout, boolean force) {
        TransitionOperator transitionOperator = new TransitionOperator(command);
        T currentState = currentState();

        if ((force || currentGraphElement instanceof State) && evaluate(currentState, nextState)) {
            run(transitionOperator, nextState, timeout, currentState);
        }
    }

    private void run(TransitionOperator command, T nextState, Integer timeout, T currentState) {
        command.run();
        currentGraphElement = new Transition(currentState, nextState, command);
        Delay delay = new Delay(command::isComplete, () -> setCurrentState(nextState)).setCancellation(command::aborted);
        if (timeout != null) delay.setMaxTimeToRun(timeout);
        scheduler.add(delay);
    }

    public void runTransition(TransitionCommand command, T nextState, Integer timeout) {
        runTransition(command, nextState, timeout, force);
    }

    public void runTransition(TransitionCommand command, T nextState) {
        runTransition(command, nextState, null, force);
    }

    public T currentState() {
        State state = currentGraphElement.getCurrentState();
        if (!enumClass.isInstance(state)) {
            throw new IllegalStateException("Current state is not of expected enum type.");
        }
        return enumClass.cast(state);
    }

    public GraphElement currentElement() {
        return currentGraphElement;
    }

    public void setting(Runnable setting, List<GraphElement> dependencies) {
        scheduler.add(new Delay(() -> !dependencies.contains(currentGraphElement), setting));
    }

    public void task(Runnable task, FiniteFieldVector<FiniteFieldVector.BinaryVector> componentVector) {
        if (componentVector.get(currentState().ordinal()) == 1) task.run();
    }

    public void abortTransition() {
        if (currentGraphElement instanceof Transition transition) {
            transition.transitionCommand().setAborted();
        }
    }

    public void override(Runnable overrideAction, T nextState) {
        if (currentGraphElement instanceof Transition transition) {
            transition.transitionCommand.setAborted();
        }

        overrideAction.run();
        setCurrentState(nextState);
    }

    public void setForce(boolean force) {
        this.force = force;
    }

    public boolean isForce() {
        return force;
    }
}