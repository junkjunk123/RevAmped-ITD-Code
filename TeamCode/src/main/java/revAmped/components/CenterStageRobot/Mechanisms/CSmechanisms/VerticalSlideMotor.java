package revAmped.components.CenterStageRobot.Mechanisms.CSmechanisms;

import com.kuriosityrobotics.shuttle.hardware.LinearMotorControl;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSwitch;
import revAmped.config.CenterStageConstants;

public class VerticalSlideMotor extends LinearMotorControl {
    public VerticalSlideMotor(HwMotor motor, HwSwitch limitSwitch) {
        this.motor = motor;
        this.limitSwitch = limitSwitch;
    }

    private final HwMotor motor;
    private final HwSwitch limitSwitch;
    private static final double TICKS_PER_METER = CenterStageConstants.TICKS_PER_METER;

    @Override
    protected boolean isBusy() {
        if (getTargetPositionMeters() <= 0) {
            if (switchIsPressed()) {
                motor.resetPosition();
                return false;
            } else {
                return true;
            }
        } else {
            return motor.isBusy();
        }
    }

    @Override
    protected void setTargetPositionMeters(double position) {
        motor.setTargetPosition((int) (position* TICKS_PER_METER));
    }

    @Override
    public double getTargetPositionMeters() {
        return motor.getTargetPosition()/ TICKS_PER_METER;
    }

    @Override
    public double getPositionMeters() {
        return motor.getCurrentPosition()/TICKS_PER_METER;
    }

    @Override
    public double getVelocityMeters() {
        return motor.getVelocity() / TICKS_PER_METER;
    }

    public boolean switchIsPressed() {
        return !limitSwitch.isTouch();
    }
}
