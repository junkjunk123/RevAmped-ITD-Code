package revAmped.components.Misc;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import revAmped.components.CommandScheduler.Scheduler;

public abstract class RevAmpedOpMode extends LinearOpMode {
    public Scheduler scheduler = new Scheduler();

    @Override
    public void runOpMode() throws InterruptedException {
        Globals.testing = false;
        Globals.disableDrive = false;
        Globals.init(telemetry);
        Logger.reset();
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

    public abstract void RevAmpedInit();
    public abstract void RevAmpedLoop();
    public void RevAmpedStart() {};
    public void RevAmpedInitLoop() {};
    public void RevAmpedStop() {};
    public abstract void update();
    public abstract OpModeType getOpModeType();

    public String getDriverStationName() {
        Class<?> opClass = this.getClass();
        if (opClass.isAnnotationPresent(TeleOp.class)) {
            return opClass.getAnnotation(TeleOp.class).name();
        } else if (opClass.isAnnotationPresent(Autonomous.class)) {
            return opClass.getAnnotation(Autonomous.class).name();
        }

        throw new RuntimeException("getDriverStationName() on an un-annotated opMode");
    }
}
