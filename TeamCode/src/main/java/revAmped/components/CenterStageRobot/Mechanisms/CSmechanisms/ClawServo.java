package revAmped.components.CenterStageRobot.Mechanisms.CSmechanisms;

import com.kuriosityrobotics.shuttle.hardware.ServoControl;
import com.qualcomm.robotcore.hardware.Servo;

public abstract class ClawServo extends ServoControl {
    public ClawServo(Servo servo, boolean flipDirection, double zeroPosition) {
        super(servo, Math.toRadians(415), Math.PI, flipDirection, zeroPosition);
    }

    public static class FrontClawServo extends ClawServo{
        public FrontClawServo (Servo servo) {
            super(servo, false, 0);
        }
    }

    public static class BackClawServo extends ClawServo{
        public BackClawServo (Servo servo) {
            super(servo, false, 0);
        }
    }
}
