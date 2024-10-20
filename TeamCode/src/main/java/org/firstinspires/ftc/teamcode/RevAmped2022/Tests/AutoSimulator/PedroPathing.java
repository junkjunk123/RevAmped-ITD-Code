package org.firstinspires.ftc.teamcode.RevAmped2022.Tests.AutoSimulator;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.MathFunctions;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Path;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.PathChain;
import org.firstinspires.ftc.teamcode.pedroPathing.pathGeneration.Point;

import java.util.ArrayList;

public class PedroPathing {
    private final ArrayList<PathChain> paths;
    private final ArrayList<StoppingDelay> delays;
    private ArrayList<Path> finishedPathChains;
    private Pose currentPose;
    private boolean atStopPoint;
    private PathChain currentPathChain;
    private final ArrayList<Path> finishedPaths;
    private boolean atPathEnd;
    private Path currentPath;

    public PedroPathing(ArrayList<PathChain> paths, ArrayList<StoppingDelay> delays) {
        this.paths = paths;
        this.delays = findClosestPointOnPath(delays);
        finishedPathChains = new ArrayList<>();
        finishedPaths = new ArrayList<>();
    }

    public ArrayList<StoppingDelay> findClosestPointOnPath(ArrayList<StoppingDelay> delays) {
        return new ArrayList<>();
    }

    public void update() throws InterruptedException {
        if (!atPathEnd) {
            for (StoppingDelay stoppingDelay : delays) {
                if (MathFunctions.distance(currentPose, stoppingDelay.point) == 0 && !atStopPoint) {
                    atStopPoint = true;
                    wait((long) stoppingDelay.delay);
                } else {
                    if (finishedPathChains != null) {
                        currentPathChain = paths.get(finishedPathChains.size());
                    } else {
                        currentPathChain = paths.get(0);
                    }

                    if (finishedPaths != null) {
                        currentPath = currentPathChain.getPath(finishedPaths.size());
                    }
                }
            }

            followPath(currentPath);
        }
    }

    public void followPath(Path path) {}
}
