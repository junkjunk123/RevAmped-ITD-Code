package revAmped.components.MathUtil.LQR;

import com.pedropathing.localization.Matrix;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.concurrent.TimeUnit;

import revAmped.components.MathUtil.Vector3;

public class LQRController {
    private SlideLQR calculator;
    private CustomLQRCoefficients coefficients;
    private int targetPosition;
    private int prevPos = 0;
    private double prevVel = 0;
    private ElapsedTime timer = new ElapsedTime();

    public LQRController(CustomLQRCoefficients customLQRCoefficients) {
        coefficients = customLQRCoefficients;
        calculator = new SlideLQR(customLQRCoefficients.getPosTol(), customLQRCoefficients.getVelTol(), customLQRCoefficients.getAccTol(), customLQRCoefficients.getRMult());
    }

    public int getTargetPosition() {
        return targetPosition;
    }

    public void setTargetPosition(int targetPosition) {
        this.targetPosition = targetPosition;
    }

    public void runToPosition(int targetPosition) {
        setTargetPosition(targetPosition);
    }

    private double run(Vector3 currentState) {
        Matrix error = new Matrix(new double[][]{
                {targetPosition - currentState.x},
                {-currentState.y},
                {-currentState.z}
        });

        return calculator.getControl(error);
    }

    public double run(int currentPosition) {
        int deltaX = currentPosition - prevPos;
        double dt = timer.seconds();
        timer.reset();
        double currentVel = (double) deltaX / dt;
        double deltaVel = currentVel - prevVel;
        double currentAccel = deltaVel / dt;
        prevPos = currentPosition;
        prevVel = currentVel;

        return run(new Vector3(currentPosition, currentVel, currentAccel));
    }

    public void updateCoefficients(CustomLQRCoefficients customLQRCoefficients) {
        if (!coefficients.equals(customLQRCoefficients)) {
            coefficients = customLQRCoefficients;
            calculator = new SlideLQR(customLQRCoefficients.getPosTol(), customLQRCoefficients.getVelTol(), customLQRCoefficients.getAccTol(), customLQRCoefficients.getRMult());
        }
    }

    public CustomLQRCoefficients getCoefficients() {
        return coefficients;
    }
}
