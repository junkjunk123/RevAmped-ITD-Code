package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.MathFunctions;

import revAmped.components.HwMotor;
import revAmped.components.HwSwitch;

public class Hslides extends HwMotor {
    public HwSwitch hslideSwitch;

    public Hslides(HwSwitch limitSwitch, HardwareMap hardwareMap, String id, DcMotor.Direction direction) throws IllegalArgumentException {
        super(hardwareMap, id, direction);
        hslideSwitch = limitSwitch;
    }

    public boolean extended() {
        return hslideSwitch.isTouch();
    }
}
