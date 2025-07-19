package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.Hardware.HwMotor;
import revAmped.components.Hardware.HwSlide2;
import revAmped.components.SlideController.STD.CustomSTDCoefficients;
import revAmped.components.SlideController.STD.STDController;

public class VslideMotor extends HwSlide2 {
    private final STDController controller = new STDController(new CustomSTDCoefficients(1.2, 0.05, 0.0002, 1.5), Constants.VSLIDE_HIGH_BASKET_DEPO);
    public static final int VSLIDE_HIGH_BASKET_DEPO = Constants.VSLIDE_HIGH_BASKET_DEPO;
    public static final int VSLIDE_LOW_BASKET_DEPO = Constants.VSLIDE_LOW_BASKET_DEPO;
    public static final int VSLIDE_SPEC_DEPO = Constants.VSLIDE_SPEC_DEPO;
    private HwMotor secondary;

    @Override
    public void buildStateMap() {
        powerMap.put(VslideMotorState.IN, () -> 0);
        powerMap.put(VslideMotorState.OUT, () -> controller.run(getCurrentPosition()));
        powerMap.put(VslideMotorState.RETRACTION, () -> -1f);
    }

    @Override
    public void buildInitMap() {
        initMap.put(VslideMotorState.IN, new InitActions());
        initMap.put(VslideMotorState.OUT, new InitActions());
        initMap.put(VslideMotorState.RETRACTION, new InitActions());
    }

    @Override
    public void updateController(int targetPosition) {
        controller.setTargetPosition(targetPosition);
    }

    public enum VslideMotorState implements SlideState {
        RETRACTION(0),
        OUT(VslideMotor.VSLIDE_SPEC_DEPO),
        IN(0);

        private final int position;

        VslideMotorState(int position) {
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

    public VslideMotor(HardwareMap hardwareMap) {
        super(hardwareMap, "vslides", Constants.VSLIDE_DIRECTION, () -> false, VslideMotorState.IN, VslideMotorState.IN);
        secondary = new HwMotor(hardwareMap, "vslides2", DcMotorSimple.Direction.REVERSE);
        retractionDetector = this::retracted;
        init();
    }

    public boolean retracted() {
        return getVelocity() < 0.75 && getCurrentPosition() < 5;
    }

    @Override
    public void init() {
        setTargetPosition(0);
        super.init();
    }

    @Override
    public VslideMotorState getCurrentState() {
        return (VslideMotor.VslideMotorState) super.getCurrentState();
    }

    public void setCurrentState(VslideMotor.VslideMotorState slideState) {
        super.setCurrentState(slideState);
    }

    public void setCurrentState(VslideMotor.VslideMotorState slideState, int position) {
        super.setCurrentState(slideState, position);
    }

    public void setCurrentState(VslideMotor.VslideMotorState slideState, boolean runToPos) {
        super.setCurrentState(slideState, runToPos);
    }

    @Override
    public int getTargetPosition() {
        return controller.getTargetPosition();
    }

    public void retract() {
        setCurrentState(VslideMotorState.RETRACTION);
    }

    @Override
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        super.setZeroPowerBehavior(behavior);
        secondary.setZeroPowerBehavior(behavior);
    }

    @Override
    public void setPower(float power) {
        super.setPower(power);
        secondary.setPower(power);
    }

    @Override
    public void stop() {
        super.stop();
        secondary.stop();
    }

    @Override
    public void setMode(DcMotor.RunMode runMode) {
        super.setMode(runMode);
        secondary.setMode(runMode);
    }
}
