package revAmped.util;

import com.qualcomm.robotcore.util.ElapsedTime;

public class LoopTimer {
    private ElapsedTime elapsedTime;

    public void begin() {
        elapsedTime.reset();
    }
}
