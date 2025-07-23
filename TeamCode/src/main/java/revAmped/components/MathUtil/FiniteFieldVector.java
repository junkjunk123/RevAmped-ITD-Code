package revAmped.components.MathUtil;

public class FiniteFieldVector<T extends FiniteFieldVector.Parameters> extends Vector {
    private final T parameters;

    public interface Parameters {
        int getFiniteField();
    }

    public FiniteFieldVector(T parameters, double... values) {
        super(values);
        this.parameters = parameters;
        applyFiniteField();
    }

    private void applyFiniteField() {
        for (int i = 0; i < values().length; i++) {
            values()[i] = mod(values()[i], parameters.getFiniteField());
        }
    }

    private double mod(double value, int field) {
        return ((value % field) + field) % field;
    }

    public int getFiniteField() {
        return parameters.getFiniteField();
    }

    @Override
    public void setValues(double[] values) {
        super.setValues(values);
        applyFiniteField();
    }

    @Override
    public void set(int i, double value) {
        super.set(i, mod(value, parameters.getFiniteField()));
    }

    @Override
    public FiniteFieldVector<T> add(Vector vector) {
        FiniteFieldVector<T> result = new FiniteFieldVector<>(parameters, super.add(vector).values());
        result.applyFiniteField();
        return result;
    }

    @Override
    public FiniteFieldVector<T> subtract(Vector vector) {
        FiniteFieldVector<T> result = new FiniteFieldVector<>(parameters, super.subtract(vector).values());
        result.applyFiniteField();
        return result;
    }

    @Override
    public double dotProduct(Vector vector) {
        return mod(super.dotProduct(vector), parameters.getFiniteField());
    }

    @Override
    public FiniteFieldVector<T> scalarMult(double scalar) {
        FiniteFieldVector<T> result = new FiniteFieldVector<>(parameters, super.scalarMult(mod(scalar, parameters.getFiniteField())).values());
        result.applyFiniteField();
        return result;
    }

    @Override
    public FiniteFieldVector<T> crossProduct(Vector vector) {
        FiniteFieldVector<T> result = new FiniteFieldVector<>(parameters, super.crossProduct(vector).values());
        result.applyFiniteField();
        return result;
    }

    @Override
    public FiniteFieldVector<T> transform(Matrix matrix) {
        FiniteFieldVector<T> result = new FiniteFieldVector<>(parameters, super.transform(matrix).values());
        result.applyFiniteField();
        return result;
    }

    @Override
    public FiniteFieldVector<T> normalize() {
        throw new UnsupportedOperationException("Normalization is not supported in finite fields");
    }

    @Override
    public FiniteFieldVector<T> clone() {
        return new FiniteFieldVector<>(parameters, values());
    }

    @Override
    public String toString() {
        return "FiniteFieldVector{" +
                "values=" + super.toString() +
                ", finiteField=" + parameters.getFiniteField() +
                '}';
    }
    
    public interface BinaryVector extends Parameters {
        @Override
        default int getFiniteField() {
            return 2; // Binary field
        }
    }

    public static BinaryVector binaryVector() {
        return new BinaryVector() {
            // No additional methods needed, just a marker interface
        };
    }
}
