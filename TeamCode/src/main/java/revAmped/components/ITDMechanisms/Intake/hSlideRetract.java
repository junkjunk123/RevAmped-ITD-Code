package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch2;
import revAmped.purepursuit.util.Range;

public class hSlideRetract {
    private volatile boolean running = false;
    private int highPosition = 0;
    private HwMotor motor;

    public hSlideRetract(HwMotor motor) {
        this.motor = motor;
    }

    public boolean isRunning() {
        return running;
    }

    public void setRunning(boolean running) {
        this.running = running;
    }

    public float retractSlowEnd(int currentPos) {
        if (currentPos < 25) {
            return -0.6f;
        }

        return -1f;
    }

    public void update(int currentPos) {
        if (running) {
            float power = retractSlowEnd(currentPos);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setPowerFaster(power);
        }
    }
}
