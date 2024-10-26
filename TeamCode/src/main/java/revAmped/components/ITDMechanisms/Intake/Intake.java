package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import java.util.ConcurrentModificationException;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.Delays.LimitSwitchDelay;
import revAmped.components.Delays.TimeDelay;
import revAmped.components.ITDMechanisms.RobotRevampedITD;
import revAmped.purepursuit.util.Range;

public class Intake {
    private final RobotRevampedITD robot;
    private DelayManager delays;
    public volatile int hslidePosition; //ERM ACTUALLY DONT CHANGE IN TELEOP FILE
    private volatile boolean limitSwitchDelayActive = false;
    private volatile boolean timeDelay1 = false;
    private final long waitTime1 = 100;
    private volatile long currentTime1 = 0;
    private volatile boolean timeDelay2 = false;
    private final long waitTime2 = 200;
    private volatile long currentTime2 = 0;
    private volatile boolean timeDelay3 = false;
    private final long waitTime3 = 1500;
    private volatile long currentTime3 = 0;
    private volatile int finalPosition;

    public Intake(RobotRevampedITD robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
    }

    public void extend(int position) {
        if (!(Math.signum(robot.hslides.getPowerFaster()) == -1f && robot.hslides.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER)) {
            finalPosition = Range.clip(position, 0, ITDConstants.HSLIDESMAX);
            robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
            robot.hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_UP);

            if (!timeDelay1) {
                timeDelay1 = true;
                currentTime1 = System.currentTimeMillis();
            }

            /*
            if (!timeDelay1) {
                delays.addDelay(new TimeDelay(100, () -> extension(finalPosition)));
                timeDelay1 = true;
            }

             */
        }
    }

    private void extension(int position) {
        timeDelay1 = false;
        extendHslides(position);
    }

    private void extendHslides(int position) {
        robot.hslides.runToPosition(position);
        hslidePosition = position;
    }

    public void retract() {
        robot.hslides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.hslides.setPower(-1f);

        if (!limitSwitchDelayActive) {
            limitSwitchDelayActive = true;
        }

        /*
        if (!limitSwitchDelayActive) {
            delays.addDelay(new LimitSwitchDelay(robot.hSwitch, true, this::resetHslides, false));
            limitSwitchDelayActive = true;
        }

         */
    }

    public void transfer() throws ConcurrentModificationException {
        goUp();

        /*
        if (!timeDelay3) {
            delays.addDelay(new TimeDelay(200, new Runnable() {
                @Override
                public void run() {
                    retract();
                    timeDelay3 = false;
                }
            }));

            timeDelay3 = true;
        }

         */

        if (!timeDelay3) {
            timeDelay3 = true;
            currentTime3 = System.currentTimeMillis();
        }
    }

    private void resetHslides() {
        limitSwitchDelayActive = false;
        robot.hslides.setPowerFaster(0f);

        if (!timeDelay2) {
            timeDelay2 = true;
            currentTime2 = System.currentTimeMillis();
        }

        /*
        if (!timeDelay2) {
            delays.addDelay(new TimeDelay(1500, new Runnable() {
                @Override
                public void run() {
                    robot.intake.setPowerFaster(0f);
                    timeDelay2 = false;
                }
            }));
            timeDelay2 = true;
        }

         */
        hslidePosition = 0;
        robot.hslideLock.setPosition(ITDConstants.HSLIDE_LOCK_DOWN);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_INIT);
    }

    public void fullExtend() {
        extend(ITDConstants.HSLIDESMAX);
    }

    public void goDown() {
        robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_COLLECT);
        robot.intake.setPowerFaster(1f);
    }

    public void goUp() {
        robot.colorSensor.setRunning(false);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
        robot.intake.setPowerFaster(1f);
    }

    public void outtake() {
        robot.intake.setPowerFaster(-1f);
    }

    public void outtake(float power) {
        if (Math.signum(power) != -1f) {
            power = - power;
        }

        robot.intake.setPowerFaster(power);
    }

    public void checkSampleColor() {
        ITDColorSensor.DetectionColor sampleColor;
        RobotRevampedITD.AllianceColor allianceColor;

        robot.colorSensor.setRunning(true);
        sampleColor = robot.colorSensor.getColor();
        allianceColor = robot.getAllianceColor();

        if (((allianceColor == RobotRevampedITD.AllianceColor.Red) && (sampleColor == ITDColorSensor.DetectionColor.Blue)) ||
                ((allianceColor == RobotRevampedITD.AllianceColor.Blue) && (sampleColor == ITDColorSensor.DetectionColor.Red))) {
            robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_OPEN);
            delays.addDelay(new TimeDelay(500, () -> robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED)));
        } else if (!(sampleColor == ITDColorSensor.DetectionColor.None)){
            outtake(0.5f);
        }
    }

    public void update() {
        /*
        if (robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_INIT) {
            checkSampleColor();
        }
         */

        if (timeDelay1 && ((System.currentTimeMillis() - currentTime1) < waitTime1)) {
            extension(finalPosition);
            timeDelay1 = false;
        }

        if (timeDelay2 && ((System.currentTimeMillis() - currentTime2) < waitTime2)) {
            robot.intake.setPowerFaster(0f);
            timeDelay2 = false;
        }

        if (timeDelay3 && ((System.currentTimeMillis() - currentTime3) < waitTime3)) {
            retract();
            timeDelay3 = false;
        }

        if (limitSwitchDelayActive && robot.hSwitch.isTouch()) {
            resetHslides();
            limitSwitchDelayActive = false;
        }
    }

    public void outtakeToggle() {
        if (robot.intake.getPowerFaster() == 0f) {
            outtake(0.5f);
        } else {
            robot.intake.setPower(0f);
        }
    }

    public void intakeToggle() {
        if (robot.intake.getPowerFaster() == 0f) {
            robot.intake.setPowerFaster(1f);
        } else {
            robot.intake.setPower(0f);
        }
    }

    public void trapdoorToggle() {
        robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        if (robot.intakeTrapdoor.getPositionFaster() == ITDConstants.INTAKE_TRAPDOOR_OPEN) {
            robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        } else {
            robot.intakeTrapdoor.setPosition(ITDConstants.INTAKE_TRAPDOOR_OPEN);
        }
    }
}
