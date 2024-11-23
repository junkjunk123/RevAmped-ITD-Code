package revAmped.components.Delays.Old;

import java.util.ConcurrentModificationException;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSlides;

public class SlideEncoderDelay extends DelayOld {
    private final HwSlides slideMotor;
    private final int threshold;
    private final boolean greater;

    public SlideEncoderDelay(HwSlides slideMotor, int threshold, boolean greater, Runnable action) {
        super(action, DelayMethod.slideMotor);
        this.slideMotor = slideMotor;
        this.threshold = threshold;
        this.greater = greater;
    }

    public void update() throws ConcurrentModificationException {
        if (slideMotor.getCurrentPosition() > threshold == greater) {
            action.run();
            completed = true;
        }
    }
}
