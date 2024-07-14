package revAmped.GVF;

import com.acmerobotics.roadrunner.geometry.Pose2d;

public class StopPoint {

    public StopPoint (Pose2d stopPoint, long delay) {
        this.stopPoint = stopPoint;
        this.delay = delay;
    }

    Pose2d stopPoint;
    long delay;

    public Pose2d getPose() {
        return stopPoint;
    }

    public long getDelay() {
        return delay;
    }


}
