package revAmped.components.Architecture;

import com.pedropathing.localization.Matrix;
import java.util.List;
import revAmped.components.MathUtil.MathUtil;
import revAmped.components.MathUtil.Vector;

public class TeleOpStateHandler {
    public Enum<? extends State> currentState;
    private Matrix adjMatrix;

    public interface State {
        List<Enum<?>> componentStates();
        default Enum<?> getComponentState(int i) {
            return componentStates().get(i);
        }
        Vector getTransitionVector();
    }

    public Matrix getAdjMatrix() {
        return adjMatrix;
    }

    private void buildAdjMatrix() {
        State[] states = currentState.getDeclaringClass().getEnumConstants();
        double[][] entries = new double[states.length][states.length];

        for (int i = 0; i < states.length; i++) {
            entries[i] = states[i].getTransitionVector().values();
        }

        adjMatrix = new Matrix(entries);
    }

    public TeleOpStateHandler(Enum<? extends State> currentState) {
        this.currentState = currentState;
        buildAdjMatrix();
    }

    public void setTransition(int row, int col, boolean transition) {
        adjMatrix.set(row, col, MathUtil.booleanToBinaryInt(transition));
    }

    public boolean evaluate(Enum<? extends State> current, Enum<? extends State> next) {
        return adjMatrix.get(current.ordinal(), next.ordinal()) == 1;
    }

    public void setCurrentState(Enum<? extends State> currentState) {
        this.currentState = currentState;
    }

    public void runTransition(Runnable command, Enum<? extends State> nextState) {
        if (evaluate(currentState, nextState)) {
            command.run();
            setCurrentState(nextState);
        }
    }

    public Enum<? extends State> getCurrentState() {
        return currentState;
    }
}
