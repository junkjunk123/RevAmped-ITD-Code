package revAmped.GVF;

import com.acmerobotics.roadrunner.geometry.Pose2d;

public class StopPoint {

    public StopPoint (Pose2d stopPoint, long delay, Runnable action) {
        this.stopPoint = stopPoint;
        this.delay = delay;
        this.action = action;
    }

    Pose2d stopPoint;
    long delay;
    Runnable action;

    public Pose2d getPose() {
        return stopPoint;
    }

    public long getDelay() {
        return delay;
    }


}
