package revAmped.components.Architecture;

import com.pedropathing.localization.Matrix;
import java.util.List;
import revAmped.components.MathUtil.MathUtil;
import revAmped.components.MathUtil.Vector;

public class TeleOpStateHandler<T extends Enum<T> & TeleOpStateHandler.State> {
    private T currentState;
    private Matrix adjMatrix;
    private final Class<T> enumClass;

    public interface State {
        List<? extends Enum<?>> componentStates();
        default Enum<?> getComponentState(int i) {
            return componentStates().get(i);
        }
        Vector getTransitionVector();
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

    public TeleOpStateHandler(T initialState) {
        this.currentState = initialState;
        this.enumClass = initialState.getDeclaringClass();
        buildAdjMatrix();
    }

    public void setTransition(int row, int col, boolean transition) {
        adjMatrix.set(row, col, MathUtil.booleanToBinaryInt(transition));
    }

    public boolean evaluate(T current, T next) {
        return adjMatrix.get(current.ordinal(), next.ordinal()) == 1;
    }

    public void setCurrentState(T currentState) {
        this.currentState = currentState;
    }

    public void runTransition(Runnable command, T nextState) {
        if (evaluate(currentState, nextState)) {
            command.run();
            setCurrentState(nextState);
        }
    }

    public T currentState() {
        return currentState;
    }
}