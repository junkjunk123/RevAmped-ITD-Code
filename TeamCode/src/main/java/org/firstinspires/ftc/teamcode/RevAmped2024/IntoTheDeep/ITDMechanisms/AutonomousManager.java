package org.firstinspires.ftc.teamcode.RevAmped2024.IntoTheDeep.ITDMechanisms;

import com.pedropathing.follower.Follower;
import com.pedropathing.pathgen.PathChain;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.Map;

import revAmped.components.CommandScheduler.Action;
import revAmped.components.CommandScheduler.Scheduler;

public class AutonomousManager {
    private ArrayList<PathChain> autoPaths = new ArrayList<>();
    private ArrayList<Action> enumeratedActions = new ArrayList<>();
    private final Follower follower;
    private final Scheduler scheduler;

    public AutonomousManager(Follower follower, Scheduler scheduler) {
        this.follower = follower;
        this.scheduler = scheduler;
    }

    public PathChain getPathChain(int state) {
        return autoPaths.get(state);
    }

    public Action getAction(int state) {
        return enumeratedActions.get(state);
    }

    public int getIndex(PathChain pathChain) {
        return autoPaths.indexOf(pathChain);
    }

    public void followPathWithAction(int index) {
        follower.followPath(autoPaths.get(index), true);
        scheduler.run(enumeratedActions.get(index));
    }

    public void run(int index) {
        scheduler.run(enumeratedActions.get(index));
    }

    public void followWithoutAction(int index) {
        follower.followPath(autoPaths.get(index));
    }
}
