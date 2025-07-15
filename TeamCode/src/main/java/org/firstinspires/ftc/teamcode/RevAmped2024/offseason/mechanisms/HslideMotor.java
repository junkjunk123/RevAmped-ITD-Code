package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.DoubleSupplier;

import revAmped.components.Hardware.HwSlide2;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.SlideController.STD.CustomSTDCoefficients;
import revAmped.components.SlideController.STD.STDController;

public class HslideMotor extends HwSlide2 {
    private final STDController controller = new STDController(new CustomSTDCoefficients(0, 0, 0, 0), Constants.HSLIDE_MAX_EXTENSION);
    private final DoubleSupplier xVel;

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
        powerMap.put(HslideMotorState.RETRACTION, () -> -1);
        powerMap.put(HslideMotorState.OUT, () -> controller.run(getCurrentPosition()));
    }

    public enum HslideMotorState implements SlideState {
        RETRACTION(0),
        OUT(FULL_EXTENSION),
        IN(0);

        private final int position;
        private Runnable init;

        HslideMotorState(int position) {
            this.position = position;
        }

        HslideMotorState(int position, Runnable init) {
            this(position);
            this.init = init;
        }

        @Override
        public int position() {
            return position;
        }

        @Override
        public void init() {
            if (init != null) init.run();
        }

        @Override
        public boolean isRetraction() {
            return this == RETRACTION;
        }
    }

    public HslideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, SlideRetractionDetector limitSwitch, DoubleSupplier xVel) {
        super(hardwareMap, id, direction, limitSwitch, HslideMotorState.IN);
        this.xVel = xVel;
    }

    public HslideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, SlideRetractionDetector limitSwitch) {
        super(hardwareMap, id, direction, limitSwitch, HslideMotorState.IN);
        this.xVel = null;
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
}
