package revAmped.components.MathUtil;

public class FieldVector<T extends FieldVector.Parameters> extends Vector {
    private final T parameters;

    public interface Parameters {
        int getFiniteField();
        int getDimension();
    }

    public FieldVector(T parameters, double... values) {
        super(values);
        if (values.length != parameters.getDimension()) {
            throw new IllegalArgumentException("Vector dimension does not match field parameters");
        }
        this.parameters = parameters;
        applyFiniteField();
    }

    private void applyFiniteField() {
        for (int i = 0; i < dim(); i++) {
            set(i, mod(get(i), parameters.getFiniteField()));
        }
    }

    private double mod(double value, int field) {
        return ((value % field) + field) % field;
    }

    @Override
    public void setValues(double[] values) {
        if (values.length != parameters.getDimension()) {
            throw new IllegalArgumentException("Vector dimension does not match field parameters");
        }
        super.setValues(values);
        applyFiniteField();
    }

    @Override
    public void set(int i, double value) {
        super.set(i, mod(value, parameters.getFiniteField()));
    }

    @Override
    public FieldVector<T> add(Vector vector) {
        if (vector.dim() != dim()) {
            throw new IllegalArgumentException("Vector dimensions must match for addition");
        }
        FieldVector<T> result = new FieldVector<>(parameters, super.add(vector).values());
        result.applyFiniteField();
        return result;
    }

    @Override
    public FieldVector<T> subtract(Vector vector) {
        if (vector.dim() != dim()) {
            throw new IllegalArgumentException("Vector dimensions must match for subtraction");
        }
        FieldVector<T> result = new FieldVector<>(parameters, super.subtract(vector).values());
        result.applyFiniteField();
        return result;
    }

    @Override
    public double dotProduct(Vector vector) {
        if (vector.dim() != dim()) {
            throw new IllegalArgumentException("Vector dimensions must match for dot product");
        }
        return mod(super.dotProduct(vector), parameters.getFiniteField());
    }

    @Override
    public FieldVector<T> scalarMult(double scalar) {
        FieldVector<T> result = new FieldVector<>(parameters, super.scalarMult(mod(scalar, parameters.getFiniteField())).values());
        result.applyFiniteField();
        return result;
    }

    @Override
    public FieldVector<T> crossProduct(Vector vector) {
        if (dim() != 3 || vector.dim() != 3) {
            throw new IllegalArgumentException("Vector dimensions must be 3 for cross product");
        }
        FieldVector<T> result = new FieldVector<>(parameters, super.crossProduct(vector).values());
        result.applyFiniteField();
        return result;
    }

    @Override
    public FieldVector<T> transform(Matrix matrix) {
        FieldVector<T> result = new FieldVector<>(parameters, super.transform(matrix).values());
        result.applyFiniteField();
        return result;
    }

    @Override
    public FieldVector<T> normalize() {
        throw new UnsupportedOperationException("Normalization is not supported in finite fields");
    }

    @Override
    public FieldVector<T> clone() {
        return new FieldVector<>(parameters, values());
    }

    @Override
    public String toString() {
        return "FieldVector{" +
                "values=" + super.toString() +
                ", finiteField=" + parameters.getFiniteField() +
                '}';
    }
}
