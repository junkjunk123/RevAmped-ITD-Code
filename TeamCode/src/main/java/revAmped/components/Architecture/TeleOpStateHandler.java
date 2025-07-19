package revAmped.components.Architecture;

import com.pedropathing.localization.Matrix;

import java.util.List;

import revAmped.components.MathUtil.Vector;

public class TeleOpStateHandler {
    public Enum<? extends State> enumeratedStates;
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

    private Matrix buildAdjMatrix() {
        enumeratedStates.
    }
}
