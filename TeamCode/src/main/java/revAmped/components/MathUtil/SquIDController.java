package revAmped.components.MathUtil;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.BooleanSupplier;

public class SquIDController {
    private double kP, kF, kL, homedConstant;
    private int deadzoneTolerance, targetPosition = 0;
    private BooleanSupplier homed;

    public SquIDController(double kP, double kF, double kL, BooleanSupplier homed, double homedConstant) {
        this.kP = kP;
        this.kF = kF;
        this.kL = kL;
        this.homedConstant = homedConstant;
        this.homed = homed;
    }

    public void updateConstants(double kP, double kF, double kL) {
        this.kP = kP;
        this.kF = kF;
        this.kL = kL;
    }

    public double run(double currentPosition) {
        double error = targetPosition - currentPosition;

        if (homed.getAsBoolean()) {
            return homedConstant;
        }

        double p = sqrt(error);
        double f = kF;
        double l;

        if (Math.abs(error) < deadzoneTolerance){
            l = 0;
        } else {
            l = lowerLimit(error);
        }

        return p + f + l;
    }

    public void runToPosition(int position, int deadzoneTolerance) {
        this.deadzoneTolerance = deadzoneTolerance;
        targetPosition = position;
    }

    private double sqrt(double error) {
        return kP*Math.sqrt(Math.abs(error))*Math.signum(error);
    }

    private double lowerLimit(double error) {
        return Math.signum(error) * kL;
    }

    public void setTargetPosition(int targetPosition) {
        this.targetPosition = targetPosition;
    }
}
