package revAmped.components.ITDMechanisms.Deposition;

import revAmped.purepursuit.util.Range;

public class VslideRetract {
    private volatile boolean running = false;
    private int highPosition = 0;

    public boolean isRunning() {
        return running;
    }

    public void setRunning(boolean running) {
        this.running = running;
    }

    public void setHighPosition(int highPosition) {
        this.highPosition = highPosition;
    }

    public float calcPower(int currentPos, float maxPower) {
        if (maxPower > 0) {
            maxPower = -maxPower;
        }

        float power = Math.abs(highPosition-currentPos)*maxPower/ (float) highPosition - maxPower;

        power = Range.clip(power, maxPower, -0.4f);

        return power;
    }
}
