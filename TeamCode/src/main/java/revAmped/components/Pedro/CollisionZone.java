package revAmped.components.Pedro;

import com.pedropathing.localization.Pose;

public interface CollisionZone {
    Pose center();
    double minXDist();
    double minYDist();
    boolean in(Pose pose);
    boolean intersection(Pose current, Pose target);
}
