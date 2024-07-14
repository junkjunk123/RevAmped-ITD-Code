package org.firstinspires.ftc.teamcode.roadrunner.purepursuit.path;

import org.firstinspires.ftc.teamcode.roadrunner.purepursuit.geometry.Point;

import java.util.ArrayList;

public class PPpathPoint extends Point {

    public boolean passed = false;

    ArrayList<Runnable> actions = new ArrayList<>();

    public PPpathPoint(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public PPpathPoint() {
        this(0, 0);
    }

    public PPpathPoint(Point other) {
        this(other.x, other.y);
    }

    public PPpathPoint addAction(Runnable action) {
        actions.add(action);
        return this;
    }

    public void markPassed() {
        if(!passed) {
            for (Runnable action : actions) {
                action.run();
            }
        }

        passed = true;
    }
}
