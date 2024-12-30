package revAmped.components.MathUtil;

import android.graphics.Color;

import androidx.annotation.NonNull;

public class RGBValue {
    private int R=0,G=0,B=0;

    public RGBValue (int R, int G, int B) {
        this.R=R;
        this.G=G;
        this.B=B;
    }

    public void setRGB(int r, int g, int b) {
        R = r;
        G = g;
        B = b;
    }

    public void setB(int b) {
        B = b;
    }

    public void setG(int g) {
        G = g;
    }

    public void setR(int r) {
        R = r;
    }

    public int getB() {
        return B;
    }

    public int getG() {
        return G;
    }

    public int getR() {
        return R;
    }

    public boolean isRed() {
        return (R > G && R>B);
    }

    public boolean isBlue() {
        return (B > R && B>G);
    }

    public boolean isGreen() {
        return (G > R && G>B);
    }

    public HSVValue toHSV() {
        float[] hsv = {0f, 0f, 0f};
        Color.RGBToHSV(R, G, B, hsv);
        return new HSVValue(hsv[0], hsv[1], hsv[2]);
    }

    @NonNull
    @Override
    public String toString() {
        return "R: " + R + " G: " + G + " B: " + B;
    }
}
