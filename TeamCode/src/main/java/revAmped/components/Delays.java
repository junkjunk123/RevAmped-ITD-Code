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
}