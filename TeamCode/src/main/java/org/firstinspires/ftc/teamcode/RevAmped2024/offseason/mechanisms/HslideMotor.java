package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms.Intake.HSlideLockServo;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;

import revAmped.components.CommandScheduler.Scheduler;
import revAmped.components.Hardware.HwServo;
import revAmped.components.Hardware.HwServo2;
import revAmped.components.Hardware.HwSlide2;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.SlideController.STD.CustomSTDCoefficients;
import revAmped.components.SlideController.STD.STDController;

public class HslideMotor extends HwSlide2 {
    private final STDController controller = new STDController(new CustomSTDCoefficients(1.2, 0, 0, 1.5), Constants.HSLIDE_MAX_EXTENSION);
    private final DoubleSupplier xVel;
    private final HSlideLockServo slideLock;
    public SlideRetractionDetector atBottom;

    public static final int FULL_EXTENSION = Constants.HSLIDE_MAX_EXTENSION;
    public static final int HALF_EXTENSION = Constants.HSLIDE_MAX_EXTENSION / 2;
    public static final int TICKS_PER_INCH = Constants.HSLIDE_TICKS_PER_INCH;

    @Override
    public void buildStateMap() {
        powerMap.put(HslideMotorState.IN, () -> {
            if (xVel != null) {
                double vel = xVel.getAsDouble();
                int pos = getCurrentPosition();
                if (pos > 10) return -0.6;
                else if ((vel > 3.5 && vel < 8) || pos > 5) return -0.2;
                else if (vel >= 8) return -0.6;
                else if (vel >= 3.5) return -0.2;
                else return 0;
            } else return 0;
        });
        powerMap.put(HslideMotorState.RETRACTION, () -> -1f);
        powerMap.put(HslideMotorState.OUT, () -> controller.run(getCurrentPosition()));
    }

    @Override
    public void buildInitMap() {
        if (slideLock != null) {
            initMap.put(HslideMotorState.IN, new InitActions(slideLock::close, 0));
            initMap.put(HslideMotorState.OUT, new InitActions(slideLock::open, 100));
            initMap.put(HslideMotorState.RETRACTION, new InitActions());
            return;
        }

        initMap.put(HslideMotorState.IN, new InitActions());
        initMap.put(HslideMotorState.OUT, new InitActions());
        initMap.put(HslideMotorState.RETRACTION, new InitActions());
    }

    @Override
    public void updateController(int targetPosition) {
        controller.setTargetPosition(targetPosition);
    }

    public enum HslideMotorState implements SlideState {
        RETRACTION(0),
        OUT(FULL_EXTENSION),
        IN(0);

        private final int position;

        HslideMotorState(int position) {
            this.position = position;
        }

        @Override
        public int position() {
            return position;
        }

        @Override
        public boolean isRetraction() {
            return this == RETRACTION;
        }
    }

    public HslideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, SlideRetractionDetector limitSwitch, DoubleSupplier xVel, Scheduler scheduler) {
        super(hardwareMap, id, direction, limitSwitch, HslideMotorState.IN, scheduler);
        this.xVel = xVel;
        slideLock = null;
        atBottom = limitSwitch;
        init();
    }

    public HslideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, SlideRetractionDetector limitSwitch, Scheduler scheduler) {
        super(hardwareMap, id, direction, limitSwitch, HslideMotorState.IN, scheduler);
        this.xVel = null;
        slideLock = null;
        atBottom = limitSwitch;
        init();
    }

    public HslideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, SlideRetractionDetector limitSwitch, HSlideLockServo slideLock, Scheduler scheduler) {
        super(hardwareMap, id, direction, limitSwitch, HslideMotorState.IN, HslideMotorState.RETRACTION, scheduler);
        this.xVel = null;
        this.slideLock = slideLock;
        atBottom = limitSwitch;
        init();
    }

    @Override
    public HslideMotorState getCurrentState() {
        return (HslideMotorState) super.getCurrentState();
    }

    public void setCurrentState(HslideMotorState slideState) {
        super.setCurrentState(slideState);
    }

    public void setCurrentState(HslideMotorState slideState, int position) {
        super.setCurrentState(slideState, position);
    }

    public void setCurrentState(HslideMotorState slideState, boolean runToPos) {
        super.setCurrentState(slideState, runToPos);
    }

    public static int inchesToTicks(double inches) {
        return (int) inches * TICKS_PER_INCH;
    }

    public static double ticksToInches(int ticks) {
        return (double) ticks / TICKS_PER_INCH;
    }

    @Override
    public int getTargetPosition() {
        return controller.getTargetPosition();
    }

    public void retract() {
        super.retract(HslideMotorState.RETRACTION);
    }

    @Override
    public void init() {
        setTargetPosition(0);
        super.init();
        retract();
    }
}
