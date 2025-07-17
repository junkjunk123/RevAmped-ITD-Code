package revAmped.components.Misc;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public final class Globals {
    public static boolean testing = false;
    public static Telemetry telemetry;

    public static void init(Telemetry telemetry) {
        Globals.telemetry = telemetry;
    }
}
