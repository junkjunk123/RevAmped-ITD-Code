package revAmped.components.Hardware;

import java.util.function.Function;
import java.util.function.Supplier;

import revAmped.components.MathUtil.KalmanFilter.KalmanFilterParameters;
/**
 * Abstract class for a cached sensor that retrieves its value from a supplier.
 * The value is cached after the first retrieval to avoid repeated calls to the supplier.
 *
 * @param <T> the type of the sensor reading
 */
public abstract class CachedSensor<T> implements HwDevice.Sensor<T> {
    protected final Supplier<T> getVal;
    private final String id;
    protected T cachedValue;

    /**
     * Constructor for CachedSensor.
     * @param id the unique identifier for the sensor
     * @param getVal a supplier that provides the sensor reading
     */
    public CachedSensor(String id, Supplier<T> getVal) {
        this.id = id;
        this.getVal = getVal;
    }

    @Override
    public T getReading() {
        return cachedValue != null ? cachedValue : (cachedValue = getVal.get());
    }

    @Override
    public String getId() {
        return id;
    };

    @Override
    public void update() {
        cachedValue = null;
    }

    public T getRaw() {
        return getVal.get();
    }

    /**
     * A simple cached value holder that caches the value returned by a supplier.
     * @param <T> the type of the cached value
     */
    public static class CachedValue<T> {
        private final Supplier<T> supplier;
        private T cachedValue;

        /**
         * Constructor for CachedValue.
         * @param supplier a supplier that provides the value to be cached
         */
        public CachedValue(Supplier<T> supplier) {
            this.supplier = supplier;
        }

        /**
         * Gets the cached value, retrieving it from the supplier if not already cached.
         * @return the cached value
         */
        public T get() {
            if (cachedValue == null) {
                cachedValue = supplier.get();
            }
            return cachedValue;
        }

        /**
         * Updates the cached value, clearing it so that the next call to get() will retrieve a new value.
         */
        public void update() {
            cachedValue = null;
        }
    }

    public static abstract class CachedNumericalSensor extends CachedSensor<Double> {
        private Double prevValue;
        private Double prevPrevValue;
        private revAmped.components.MathUtil.KalmanFilter kalmanFilter;
        private Function<Double, Double> lowPassFilter;

        /**
         * Constructor for CachedSensor.
         *
         * @param id     the unique identifier for the sensor
         * @param getVal a supplier that provides the sensor reading
         */
        public CachedNumericalSensor(String id, Supplier<Double> getVal) {
            super(id, getVal);

            Class<?> sensorClass = getClass();

            if (sensorClass.isAnnotationPresent(LowPassFilter.class)) {
                LowPassFilter filterConstants = sensorClass.getAnnotation(LowPassFilter.class);
                lowPassFilter = filterConstants.scale() ? t -> t * filterConstants.weight() : t -> filterConstants.weight();
            } else if (sensorClass.isAnnotationPresent(KalmanFilter.class)) {
                KalmanFilter filterConstants = sensorClass.getAnnotation(KalmanFilter.class);
                kalmanFilter = new revAmped.components.MathUtil.KalmanFilter(new KalmanFilterParameters(
                        filterConstants.modelCovariance(), filterConstants.dataCovariance()));
            }
        }

        @Override
        public Double getReading() {
            if (cachedValue == null) {
                Double val = getVal.get();

                if (lowPassFilter == null && kalmanFilter == null || prevPrevValue == null)  {
                    cachedValue = val;
                    return cachedValue;
                }

                if (prevValue == null) {
                    if (kalmanFilter != null) kalmanFilter.reset();
                    cachedValue = val;
                    return cachedValue;
                }

                double projection = prevValue * 2 - prevPrevValue;
                prevPrevValue = prevValue;
                prevValue = cachedValue;

                if (kalmanFilter == null) {
                    double filterScalar = lowPassFilter.apply(val);
                    cachedValue = filterScalar * val + (1 - filterScalar) * projection;
                } else {
                    kalmanFilter.update(val, projection);
                    cachedValue = kalmanFilter.getState();
                }
            }

            return cachedValue;
        }
    }
}
