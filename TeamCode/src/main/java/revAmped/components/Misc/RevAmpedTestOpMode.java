package revAmped.components.Misc;

public class RevAmpedTestOpMode{
    public RevAmpedOpMode opMode;

    public void convertToTest(RevAmpedOpMode tester) {
        opMode.scheduler = tester.scheduler;
        opMode.hardwareMap = tester.hardwareMap;
        opMode.telemetry = tester.telemetry;
        opMode.gamepad1 = tester.gamepad1;
        opMode.gamepad2 = tester.gamepad2;
    }

    public RevAmpedTestOpMode(RevAmpedOpMode opMode) {
        this.opMode = opMode;
    }

    public void init() {
        opMode.RevAmpedInit();
    }

    public void start() {
        opMode.RevAmpedStart();
    }

    public void loop() {
        opMode.RevAmpedLoop();
    }

    public void update() {
        opMode.update();
    }

    public void stop() {
        opMode.stop();
    }

    public OpModeType getOpModeType() {
        return opMode.getOpModeType();
    }
}
