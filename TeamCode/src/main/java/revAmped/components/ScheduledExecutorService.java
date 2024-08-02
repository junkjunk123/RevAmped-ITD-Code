package revAmped.components;

import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledThreadPoolExecutor;
import java.util.concurrent.TimeUnit;

public class ScheduledExecutorService {
    public static java.util.concurrent.ScheduledExecutorService createScheduledExecutor() {
        ScheduledThreadPoolExecutor ses = new ScheduledThreadPoolExecutor(32,
                Executors.defaultThreadFactory());
        ses.setMaximumPoolSize(64);
        ses.setKeepAliveTime(60_000, TimeUnit.MILLISECONDS);
        return ses;
    }
}
