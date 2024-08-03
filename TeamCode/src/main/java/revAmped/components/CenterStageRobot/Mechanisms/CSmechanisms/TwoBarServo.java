package revAmped.components.CenterStageRobot.Mechanisms.CSmechanisms;

import com.kuriosityrobotics.shuttle.hardware.ServoControl;
import com.qualcomm.robotcore.hardware.Servo;

public class TwoBarServo extends ServoControl {

    public TwoBarServo(Servo servo) {
        super(servo, Math.toRadians(415), Math.PI, false, 0);
    }
}
