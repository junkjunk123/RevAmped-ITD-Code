package revAmped.components.CommandScheduler;

import java.util.HashMap;
import java.util.HashSet;
import java.util.Set;

public class DelayChainManager {
    private final HashMap<String, DelayChain> chains = new HashMap<>();

    public void add(DelayChain chain, String name) {
        chains.put(name, chain);
    }

    public void update() {
        chains.forEach((s, d) -> {if (d.isActive()) d.update();});
    }

    public void clear() {
        chains.clear();
    }

    public void run(String identifier) {
        DelayChain chain = chains.get(identifier);

        if (chain != null) {
            chain.run();
        } else {
            throw new IllegalArgumentException("No delay chain found with identifier: " + identifier);
        }
    }

    public boolean isFinished(String identifier) {
        DelayChain chain = chains.get(identifier);

        if (chain != null) {
            return chain.isCompleted();
        } else {
            throw new IllegalArgumentException("No delay chain found with identifier: " + identifier);
        }
    }
}