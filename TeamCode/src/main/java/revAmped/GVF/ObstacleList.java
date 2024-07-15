package revAmped.GVF;

import java.util.ArrayList;
import java.util.List;

public class ObstacleList {
    public final List<Obstacle> Obstacles;

    public ObstacleList() {
        Obstacles = new ArrayList<Obstacle>();
    }

    public void addStopPoint(Obstacle p) {
        Obstacles.add(p);
    }

    public void removeStopPoint(Obstacle p) {
        Obstacles.remove(p);
    }
}
