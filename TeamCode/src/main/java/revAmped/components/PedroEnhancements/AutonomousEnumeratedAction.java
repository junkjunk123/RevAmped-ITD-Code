package revAmped.components.PedroEnhancements;

import com.pedropathing.follower.Follower;

import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

public abstract class AutonomousEnumeratedAction {
    protected boolean completed = false;
    protected boolean initCompleted = false;
    protected abstract void init();
    protected abstract void loop();
    public abstract boolean finishedDriving();
    public String identifier() {return "";}
    public NextStateGenerator nextStateGenerator() {return i -> i+1;}

    public boolean update() {
        if (!initCompleted) {
            init();
            initCompleted = true;
        } else if (!completed) {
            loop();
        }

        return completed;
    }

    public static AutonomousEnumeratedAction createAction(Runnable init, Consumer<Runnable> loop, BooleanSupplier finishedDriving, String identifier) {
        return new AutonomousEnumeratedAction() {
            @Override
            protected void init() {
                init.run();
            }

            @Override
            protected void loop() {
                loop.accept(() -> completed = true);
            }

            @Override
            public boolean finishedDriving() {
                return finishedDriving.getAsBoolean();
            }

            @Override
            public String identifier() {
                return identifier;
            }
        };
    }

    public static AutonomousEnumeratedAction createAction(Runnable init, Consumer<Runnable> loop, BooleanSupplier finishedDriving) {
        return new AutonomousEnumeratedAction() {
            @Override
            protected void init() {
                init.run();
            }

            @Override
            protected void loop() {
                loop.accept(() -> completed = true);
            }

            @Override
            public boolean finishedDriving() {
                return finishedDriving.getAsBoolean();
            }
        };
    }

    public static AutonomousEnumeratedAction createAction(Runnable init, Consumer<Runnable> loop, BooleanSupplier finishedDriving, NextStateGenerator nextStateGenerator) {
        return new AutonomousEnumeratedAction() {
            @Override
            protected void init() {
                init.run();
            }

            @Override
            protected void loop() {
                loop.accept(() -> completed = true);
            }

            @Override
            public boolean finishedDriving() {
                return finishedDriving.getAsBoolean();
            }

            @Override
            public NextStateGenerator nextStateGenerator() {
                return nextStateGenerator;
            }
        };
    }

    public static AutonomousEnumeratedAction createAction(Runnable init, Consumer<Runnable> loop, BooleanSupplier finishedDriving, NextStateGenerator nextStateGenerator, String identifier) {
        return new AutonomousEnumeratedAction() {
            @Override
            protected void init() {
                init.run();
            }

            @Override
            protected void loop() {
                loop.accept(() -> completed = false);
            }

            @Override
            public boolean finishedDriving() {
                return finishedDriving.getAsBoolean();
            }

            @Override
            public NextStateGenerator nextStateGenerator() {
                return nextStateGenerator;
            }

            @Override
            public String identifier() {
                return identifier;
            }
        };
    }

    public interface NextStateGenerator {
        int nextState(int current);
    }

    public static BooleanSupplier followerBusy(Follower follower) {
        return () -> !follower.isBusy();
    }
}
