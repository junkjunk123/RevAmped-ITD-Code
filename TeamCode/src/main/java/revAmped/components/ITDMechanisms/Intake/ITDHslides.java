package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch;

public class ITDHslides extends HwMotor {
    public HwSwitch hslideSwitch;

    public ITDHslides(HwSwitch limitSwitch, HardwareMap hardwareMap, String id, DcMotor.Direction direction) throws IllegalArgumentException {
        super(hardwareMap, id, direction);
        hslideSwitch = limitSwitch;
    }

    public boolean extended() {
        return hslideSwitch.isTouch();
    }
}
