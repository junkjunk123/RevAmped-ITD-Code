package revAmped.components.ITDMechanisms;

import com.qualcomm.robotcore.hardware.Gamepad;

import revAmped.components.GamepadDevices.Button2;
import revAmped.components.GamepadDevices.RevAmpedGamepad;
import revAmped.components.ITDMechanisms.Intake.ITDColorSensor;

public class ITDRevAmpedGamepad extends RevAmpedGamepad {
    public ITDRevAmpedGamepad(Gamepad gamepad) {
        super(gamepad);
    }

    public void sendGamepadSignals(ITDColorSensor.DetectionColor color){
        rumble(0.5, 0.5, 500);
        sendLEDS(color);
    }

    public void sendLEDS(ITDColorSensor.DetectionColor color) {
        if (color == ITDColorSensor.DetectionColor.Yellow) {
            setLED(1,1,0,2500);
        } else if (color == ITDColorSensor.DetectionColor.Red) {
            setLED(1,0,0,2500);
        } else if (color == ITDColorSensor.DetectionColor.Blue) {
            setLED(0,0,1,2500);
        }
    }

    public void sendGamepadSignalsSampleDetection(boolean isAllianceSpecific) {
        rumble(0.5, 0.5, 500);
        if (isAllianceSpecific) {
            setLED(0, 1, 0, 2500);
        } else {
            setLED(1,1,0,2500);
        }
    }
}