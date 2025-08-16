package revAmped.components.Pedro;

import com.pedropathing.localization.Pose;

public record RectangularCollisionZone(Pose center, double minXDist, double minYDist) implements CollisionZone {
    @Override
    public boolean in(Pose pose) {
        return Math.abs(center.getX() - pose.getX()) < minXDist || Math.abs(center.getY() - pose.getY()) < minYDist;
    }

    @Override
    public boolean intersection(Pose current, Pose target) {

    }
}
