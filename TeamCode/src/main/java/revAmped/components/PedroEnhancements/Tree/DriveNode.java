package revAmped.components.PedroEnhancements.Tree;

import com.pedropathing.follower.Follower;
import com.pedropathing.pathgen.PathChain;

import java.util.function.BooleanSupplier;

public class DriveNode implements Node {
    private PathChain pathChain;
    private Follower follower;
    private BooleanSupplier isComplete;
    private boolean complete = false;

    public DriveNode(Follower follower, PathChain chain, BooleanSupplier isComplete) {
        this.follower = follower;
        this.pathChain = chain;
        this.isComplete = isComplete;
    }

    @Override
    public boolean isComplete() {
        return complete;
    }

    @Override
    public void run() {
        follower.followPath(pathChain);
    }

    @Override
    public void update() {
        if (!complete && isComplete.getAsBoolean()) {
            complete = true;
        }
    }
}
