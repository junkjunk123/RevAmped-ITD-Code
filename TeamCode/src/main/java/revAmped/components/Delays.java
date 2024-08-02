package revAmped.components;

import java.util.concurrent.TimeUnit;

public class Delays {
    public static void delaySeconds (long seconds) throws InterruptedException {
        try {
            Thread.sleep(seconds*1000);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    public static void waitUntil(boolean condition) {
        while (!condition) {
            try {
                Thread.sleep(100);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }

    public static void waitUntil(boolean condition, long seconds) {
        long timestamp = System.currentTimeMillis();
        while (!condition && !(System.currentTimeMillis() - timestamp < seconds*1000)) {
            try {
                Thread.sleep(100);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
        }
    }
}