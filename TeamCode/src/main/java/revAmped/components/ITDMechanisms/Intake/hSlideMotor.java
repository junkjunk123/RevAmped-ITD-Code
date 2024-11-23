package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwDevice;
import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSlides;
import revAmped.components.Hardware.HwSwitch;

public class hSlideMotor extends HwSlides {
    public hSlideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch) {
        super(hardwareMap, id, direction, limitSwitch);
    }

    public void retract() {
        retract(() -> {
            if (getCurrentPosition() < 25) {
                return -0.8f;
            } else {
                return -1f;
            }
        });
    }
}
