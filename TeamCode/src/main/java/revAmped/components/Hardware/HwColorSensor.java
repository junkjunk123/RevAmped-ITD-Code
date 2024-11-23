package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.MathUtil.HSVValue;
import revAmped.components.MathUtil.RGBValue;

public class HwColorSensor extends HwDevice {
    private ColorSensor colorSensor;
    private volatile RGBValue rgbValues;
    private volatile HSVValue hsvValues;

    public HwColorSensor(HardwareMap hardwareMap, String id) {
        super(id);
        colorSensor = hardwareMap.get(ColorSensor.class, id);
        rgbValues = new RGBValue(0,0,0);
        hsvValues = new HSVValue(0,0,0);
    }

    public int getAlpha() {
        return colorSensor.alpha();
    }

    protected void updateRGBValues() {
        rgbValues = new RGBValue(colorSensor.red(), colorSensor.green(), colorSensor.blue());
    }

    protected void updateHSVValues() {
        if (rgbValues == null) {
            updateRGBValues();
        }

        hsvValues = new HSVValue(rgbValues.toHSV().getH(), rgbValues.toHSV().getS(), rgbValues.toHSV().getV());
    }

    public void update() {
        rgbValues = null;
        hsvValues = null;
    }

    public HSVValue getHSVValues() {
        if (hsvValues == null) {
            updateHSVValues();
        }

        return hsvValues;
    }

    public RGBValue getRGBValues() {
        if (rgbValues == null) {
            updateRGBValues();
        }

        return rgbValues;
    }
}
