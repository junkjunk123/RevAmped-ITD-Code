package revAmped.components.ITDMechanisms;

import com.qualcomm.robotcore.hardware.Gamepad;

import revAmped.components.GamepadDevices.Button2;
import revAmped.components.GamepadDevices.RevAmpedGamepad;

public class ITDRevAmpedGamepad1 extends RevAmpedGamepad {
    public final Button2 right_trigger_button;
    public final Button2 left_trigger_button;

    public ITDRevAmpedGamepad1(Gamepad gamepad) {
        super(gamepad);
        right_trigger_button = new Button2(right_trigger > 0.15f);
        left_trigger_button = new Button2(left_trigger > 0.15f);
    }

    public void update() {
        super.update();
        right_trigger_button.update(right_trigger > 0.15f);
        left_trigger_button.update(left_trigger > 0.15f);
    }
}
