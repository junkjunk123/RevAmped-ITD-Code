package revAmped.GVF;

import static revAmped.GVF.GVFConstants.pathEndHeadingConstraint;
import static revAmped.GVF.GVFConstants.pathEndTranslationalConstraint;

import com.acmerobotics.roadrunner.geometry.Pose2d;

import java.util.ArrayList;
import java.util.List;

public class StopPointList {
    public final List<StopPoint> stopPoints;

    public StopPointList() {
        stopPoints = new ArrayList<StopPoint>();
    }

    public void addStopPoint(StopPoint p) {
        stopPoints.add(p);
    }

    public void removeStopPoint(StopPoint p) {
        stopPoints.remove(p);
    }

    public void removeClosestStopPoint() {
        stopPoints.remove(0);
    }

    public double headingGoal(int current) {
        return stopPoints.get(current).getPose().getHeading();
    }
    public void runAction(int current) {
        stopPoints.get(current).action.run();
    }
    public boolean atClosestStopPoint(Pose2d currentPos) {
        if (MathFunctions.distance(currentPos,stopPoints.get(0).getPose()) <= pathEndTranslationalConstraint) return true;
        return false;
    }

    public boolean atClosestStopPoint(Pose2d currentPos, int current) {
        if (MathFunctions.distance(currentPos,stopPoints.get(current).getPose()) <= pathEndTranslationalConstraint) return true;
        return false;
    }

    public double deltaClosestStopPointHeading (Pose2d currentPos) {
        return MathFunctions.deltaHeading(currentPos,stopPoints.get(0).getPose());
    }

    public boolean isHeadingAtClosestStopPoint (Pose2d currentPos) {
        if (MathFunctions.deltaHeading(currentPos,stopPoints.get(0).getPose()) <= pathEndHeadingConstraint) return true;
        return false;
    }
}
