package revAmped.components.MathUtil.LQR;

import java.util.Objects;

import revAmped.components.MathUtil.SlideController;

public class CustomLQRCoefficients implements SlideController.SlideConstants {
    public double posTol;
    public double velTol;
    public double accTol;
    public double RMult;

    public CustomLQRCoefficients(double posTol, double velTol, double accTol, double RMult) {
        this.posTol = posTol;
        this.velTol = velTol;
        this.accTol = accTol;
        this.RMult = RMult;
    }

    public void setAccTol(double accTol) {
        this.accTol = accTol;
    }

    public void setPosTol(double posTol) {
        this.posTol = posTol;
    }

    public void setVelTol(double velTol) {
        this.velTol = velTol;
    }

    public void setRMult(double RMult) {
        this.RMult = RMult;
    }

    public double getAccTol() {
        return accTol;
    }

    public double getPosTol() {
        return posTol;
    }

    public double getVelTol() {
        return velTol;
    }

    public double getRMult() {
        return RMult;
    }

    @Override
    public boolean equals(Object o) {
        if (this == o) return true;
        if (!(o instanceof CustomLQRCoefficients that)) return false;
        return Double.compare(getPosTol(), that.getPosTol()) == 0 && Double.compare(getVelTol(), that.getVelTol()) == 0 && Double.compare(getAccTol(), that.getAccTol()) == 0 && Double.compare(getRMult(), that.getRMult()) == 0;
    }

    @Override
    public int hashCode() {
        return Objects.hash(getPosTol(), getVelTol(), getAccTol(), getRMult());
    }
}
