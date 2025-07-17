package revAmped.components.Misc;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import revAmped.components.CommandScheduler.Scheduler;

public final class Globals {
    public static boolean testing = false;
    public static Scheduler scheduler;
    public static Telemetry telemetry;

    public static void init(Scheduler scheduler, Telemetry telemetry) {
        Globals.scheduler = scheduler;
        Globals.telemetry = telemetry;
    }
}
