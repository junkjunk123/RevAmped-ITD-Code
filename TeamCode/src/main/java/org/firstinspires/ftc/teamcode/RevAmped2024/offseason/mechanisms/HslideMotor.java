package org.firstinspires.ftc.teamcode.RevAmped2024.offseason.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.function.DoubleSupplier;

import revAmped.components.Hardware.HwSlide2;
import revAmped.components.Hardware.HwSwitch;
import revAmped.components.SlideController.STD.CustomSTDCoefficients;
import revAmped.components.SlideController.STD.STDController;

public class HslideMotor extends HwSlide2 {
    public STDController controller = new STDController(new CustomSTDCoefficients(0, 0, 0, 0));
    private final DoubleSupplier xVel;

    @Override
    public void buildStateMap() {
        powerMap.put(HslideMotorState.IN, ());
    }

    public enum HslideMotorState implements SlideState {
        RETRACTION,
        OUT,
        IN;

        @Override
        public int position() {
            return 0;
        }

        @Override
        public boolean isRetraction() {
            return SlideState.super.isRetraction();
        }
    }

    public HslideMotor(HardwareMap hardwareMap, String id, DcMotorSimple.Direction direction, HwSwitch limitSwitch, HslideMotorState restState, DoubleSupplier xVel) {
        super(hardwareMap, id, direction, limitSwitch, restState);
        this.xVel = xVel;
    }
}
