package revAmped.components.Hardware;

import java.util.function.Supplier;

/**
 * Abstract class for a cached sensor that retrieves its value from a supplier.
 * The value is cached after the first retrieval to avoid repeated calls to the supplier.
 *
 * @param <T> the type of the sensor reading
 */
public abstract class CachedSensor<T> implements HwDevice.Sensor<T> {
    private final Supplier<T> getVal;
    private String id;
    private T cachedValue;

    /**
     * Constructor for CachedSensor.
     * @param id the unique identifier for the sensor
     * @param getVal a supplier that provides the sensor reading
     */
    public CachedSensor(String id, Supplier<T> getVal) {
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
}
