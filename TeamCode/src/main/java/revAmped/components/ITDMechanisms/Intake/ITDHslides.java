package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.Delays.LimitSwitchDelay;
import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch;

public class ITDHslides {
    private final HwSwitch hSwitch;
    private final HwMotor motor;
    private DelayManager delays;

    public ITDHslides(HwSwitch hwSwitch, HwMotor motor, DelayManager delays) throws IllegalArgumentException {
        this.hSwitch = hwSwitch;
        this.motor = motor;
        this.delays = delays;
    }

    public HwSwitch getLimitSwitch() {
        return hSwitch;
    }

    public void fullExtension() {
        motor.runToPosition(ITDConstants.HSLIDESMAX);
    }

    public void retract() {
        motor.setPower(-1f);
        delays.addDelay(new LimitSwitchDelay(hSwitch, true, () -> motor.setPower(0f), false));
    }

    public void update() {
        motor.update();
        hSwitch.update();
    }

    public boolean isRetract() {
        boolean stop = false;

        if (!(Math.signum(motor.getPowerFaster()) == -1f)) {
            return false;
        }

        for (int i = 0; i < delays.getDelays().size() && !stop; i++) {
            if (delays.getDelays().get(i).getDelayMethod() == Delay.DelayMethod.limitSwitch) {
                stop = true;
            }
        }

        return stop;
    }

    public void runToPosition(int position) {
        if (!isRetract()) {
            motor.runToPosition(position);
        }
    }
}