package revAmped.components;

import com.qualcomm.robotcore.hardware.Gamepad;

public class Gamepads {
    public void initGamepads (Gamepad gamepadPrevious1, Gamepad gamepadCurrent1, Gamepad gamepadPrevious2, Gamepad gamepadCurrent2) {
        gamepadPrevious1 = new Gamepad();
        gamepadCurrent1 = new Gamepad();
        gamepadPrevious2 = new Gamepad();
        gamepadCurrent2 = new Gamepad();

        gamepadPrevious1.reset();
        gamepadPrevious2.reset();
        gamepadCurrent1.reset();
        gamepadCurrent2.reset();
    }

    public void updateGamepads (Gamepad gamepadPrevious1, Gamepad gamepadCurrent1, Gamepad gamepadPrevious2, Gamepad gamepadCurrent2, Gamepad gamepad1, Gamepad gamepad2) {
        gamepadPrevious1.copy(gamepadCurrent1);
        gamepadPrevious2.copy(gamepadCurrent2);

        gamepadCurrent1.copy(gamepad1);
        gamepadCurrent2.copy(gamepad2);
    }

    public boolean risingEdge (boolean previous, boolean current) {
        if (current && !previous) {
            return true;
        } else {
            return false;
        }
    }

    public boolean fallingEdge (boolean previous, boolean current) {
        if (!current && previous) {
            return true;
        } else {
            return false;
        }
    }
}
