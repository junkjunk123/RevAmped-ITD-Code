package revAmped.components.Delays;

import revAmped.components.Hardware.HwSwitch;

public class LimitSwitchDelay extends Delay {
    private final HwSwitch limitSwitch;
    private final boolean wantTrue;

    public LimitSwitchDelay(HwSwitch limitSwitch, boolean wantTrue, Runnable action) {
        super(action, DelayMethod.limitSwitch);
        this.limitSwitch = limitSwitch;
        this.wantTrue = wantTrue;
    }

    public void update() {
        limitSwitch.setRunning(true);
        if (limitSwitch.isTouching() == wantTrue && !completed) {
            action.run();
            completed = true;
        }
    }
}
