package revAmped.components.ITDMechanisms.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RevAmped2024.TeleOp.IntoTheDeep.Utils.ITDConstants;

import revAmped.components.Delays.Delay;
import revAmped.components.Delays.DelayManager;
import revAmped.components.Delays.LimitSwitchDelay;
import revAmped.components.Delays.TimeDelay;
import revAmped.components.ITDMechanisms.RobotRevampedITD;

public class Intake {
    private final RobotRevampedITD robot;
    private DelayManager delays;
    public volatile int hslidePosition; //ERM ACTUALLY DONT CHANGE IN TELEOP FILE

    public Intake(RobotRevampedITD robot, DelayManager delays) {
        this.robot = robot;
        this.delays = delays;
    }

    public void extend(int position) {
        if (!(Math.signum(robot.hslides.getPowerFaster()) == -1f && robot.hslides.getMode() == DcMotor.RunMode.RUN_WITHOUT_ENCODER)) {
            robot.hslides.runToPosition(position);
        } else {
            for (Delay delay : delays.getDelays()) {
                if (delay.getDelayMethod() == Delay.DelayMethod.limitSwitch) {
                    delays.removeDelay(delay);
                }
            }
            robot.hslides.runToPosition(position);
        }

        hslidePosition = position;
    }

    public void retract() {
        robot.hslides.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.hslides.setPowerFaster(-1f);

        delays.addDelay(new LimitSwitchDelay(robot.hSwitch,true,this::resetHslides, false));
    }

    public void resetHslides() {
        robot.hslides.setPowerFaster(0f);
        hslidePosition = 0;
    }

    public void fullExtend() {
        extend(ITDConstants.HSLIDESMAX);
    }

    public void goDown() {
        robot.intakeTrapdoor.setPositionFaster(ITDConstants.INTAKE_TRAPDOOR_CLOSED);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_DOWN);
        robot.intake.setPowerFaster(1f);
    }

    public void goUp() {
        robot.colorSensor.setRunning(false);
        robot.intakeFlipper.setPositionFaster(ITDConstants.INTAKE_FLIPPER_UP);
        robot.intake.setPowerFaster(0f);
    }

    public void outtake() {
        robot.intake.setPowerFaster(-1f);
    }

    public void outtake(float power) {
        if (Math.signum(power) == -1f) {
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
            robot.intakeTrapdoor.setPositionFaster(ITDConstants.INTAKE_TRAPDOOR_OPEN);
            delays.addDelay(new TimeDelay(500, () -> robot.intakeTrapdoor.setPositionFaster(ITDConstants.INTAKE_TRAPDOOR_CLOSED)));
        } else {
            outtake(0.65f);
        }
    }

    public void update() {
        if (robot.intakeFlipper.getPositionFaster() == ITDConstants.INTAKE_FLIPPER_DOWN) {
            checkSampleColor();
        }
    }
}
