package revAmped.components;

import java.util.ArrayList;

public class DelayManager {
    private ArrayList<Delay> delays = new ArrayList<>();

    public void addDelay(Delay delay) {
        delays.add(delay);
    }

    public void removeDelay(Delay delay) {
        delays.remove(delay);
    }

    public void addDelay(long timeCondition, Runnable action) {
        delays.add(new Delay(timeCondition, action));
    }

    public void update() {
        for (Delay delay : delays) {
            delay.update();
        }
    }
}
