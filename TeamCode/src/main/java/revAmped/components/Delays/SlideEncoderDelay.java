package revAmped.components.Delays;

import revAmped.components.Hardware.HwMotor;

public class SlideEncoderDelay extends Delay{
    private final HwMotor slideMotor;
    private final int threshold;
    private final boolean greater;

    public SlideEncoderDelay(HwMotor slideMotor, int threshold, boolean greater, Runnable action) {
        super(action, DelayMethod.slideMotor);
        this.slideMotor = slideMotor;
        this.threshold = threshold;
        this.greater = greater;
    }

    public void update() {
        if (slideMotor.getCurrentPosition() > threshold == greater) {
            action.run();
            completed = true;
        }
    }
}
