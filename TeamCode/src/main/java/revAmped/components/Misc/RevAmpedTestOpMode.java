package revAmped.components.Misc;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public abstract class RevAmpedTestOpMode extends RevAmpedOpMode {
    public abstract void initialize(RevAmpedOpMode op);
    public void telemetryLog(Telemetry telemetry) {
        this.telemetry = new MultipleTelemetry(FtcDashboard.getInstance().getTelemetry(), telemetry);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Globals.testing = false;
        telemetryLog(this.telemetry);
        Globals.init(scheduler, telemetry);
        initialize(this);
        RevAmpedInit();

        while (opModeInInit()) {
            RevAmpedInitLoop();
        }

        waitForStart();

        RevAmpedStart();

        while (opModeIsActive()) {
            update();
            scheduler.update();
            RevAmpedLoop();

            if (isStopRequested()) {
                scheduler.clear();
                RevAmpedStop();
            }
        }
    }
}
