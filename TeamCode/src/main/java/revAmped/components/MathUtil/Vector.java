package revAmped.components.MathUtil;

import androidx.annotation.NonNull;

import com.pedropathing.localization.Matrix;

import java.util.Arrays;

public class Vector {
    private double[] values;

    public Vector(double... values) {
        this.values = values;
    }

    public Vector() {
        this.values = new double[0];
    }

    public int dim() {
        return values.length;
    }

    public double get(int i) {
        return values[i];
    }

    public void setValues(double[] values) {
        this.values = values;
    }

    public void set(int i, double value) {
        values[i] = value;
    }

    public Vector add(Vector vector) {
        double[] vals = values;
        for (int i = 0; i < values.length; i++) vals[i] += vector.get(i);
        return new Vector(vals);
    }

    public Vector subtract(Vector vector) {
        double[] vals = values;
        for (int i = 0; i < values.length; i++) vals[i] -= vector.get(i);
        return new Vector(vals);
    }

    public double dotProduct(Vector vector) {
        double[] vals = values;

        for (int i = 0; i < values.length; i++) {
            vals[i] *= vector.get(i);
        }

        return Arrays.stream(vals).sum();
    }

    public double magnitude() {
        return Math.sqrt(dotProduct(this));
    }

    public double magSquared() {
        return dotProduct(this);
    }

    public double distance(Vector vector) {
        return subtract(vector).magnitude();
    }

    public double distSquared(Vector vector) {
        return subtract(vector).magSquared();
    }

    public double angle(Vector vector) {
        return Math.acos(dotProduct(vector) / (magnitude() * vector.magnitude()));
    }

    public Vector normalize() {
        return scalarMult(1 / magnitude());
    }

    public Vector crossProduct(Vector vector) {
        if (this.dim() != 3 || vector.dim() != 3) {
            throw new IllegalArgumentException("Vector dimensions must be 3 for cross product");
        }

        double x = this.get(1) * vector.get(2) - this.get(2) * vector.get(1);
        double y = this.get(2) * vector.get(0) - this.get(0) * vector.get(2);
        double z = this.get(0) * vector.get(1) - this.get(1) * vector.get(0);

        return new Vector(x, y, z);
    }

    public Vector transform(Matrix matrix) {
        double[] vals = new double[matrix.getRows()];
        for (int i = 0; i < values.length; i++) {
            for (int j = 0; j < matrix.getRows(); j++) {
                vals[j] += values[i] * matrix.get(i, j);
            }
        }

        return new Vector(vals);
    }

    public Vector scalarMult(double scalar) {
        double[] vals = values;
        for (int i = 0; i < values.length; i++) vals[i] *= scalar;
        return new Vector(vals);
    }

    public double[] values() {
        return values;
    }

    @NonNull
    @Override
    public String toString() {
        return Arrays.toString(values);
    }

    @Override
    public Vector clone() {
        return new Vector(values);
    }
}
