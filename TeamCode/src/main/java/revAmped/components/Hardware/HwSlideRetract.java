package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.Supplier;

public class HwSlideRetract {
    private boolean retract = false;
    private Supplier<Float> power;
    private HwSwitch limitSwitch;
    private DcMotorEx motor;
    private Runnable action;

    public HwSlideRetract(DcMotorEx motor, HwSwitch limitSwitch) {
        this.motor = motor;
        this.limitSwitch = limitSwitch;
    }

    public boolean isRetract() {
        return retract;
    }

    public void setRetract(Supplier<Float> power, Runnable action) {
        this.retract = true;
        this.power = power;
        this.action = action;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void stop() {
        retract = false;
    }

    public void update() {
        if (retract) {
            if (limitSwitch.isTouch()) {
                retract = false;
                motor.setPower(0f);
                action.run();
                action = null;
            } else {
                float currentPower = power.get();

                if (Math.signum(currentPower) > 0) {
                    currentPower = -currentPower;
                }

                motor.setPower(currentPower);
            }
        }
    }
}
