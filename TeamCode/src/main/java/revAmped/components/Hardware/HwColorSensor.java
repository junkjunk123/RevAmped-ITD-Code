package revAmped.components.Hardware;

import static android.graphics.Color.red;

import android.graphics.Color;
import android.graphics.ColorSpace;

import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import revAmped.components.MathUtil.HSVValue;
import revAmped.components.MathUtil.RGBValue;

public class HwColorSensor extends HwDevice {
    private NormalizedColorSensor colorSensor;
    private RGBValue rgbValues;
    private HSVValue hsvValues;
    private Float alpha;

    public HwColorSensor(HardwareMap hardwareMap, String id) {
        super(id);
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, id);
        rgbValues = new RGBValue(0,0,0);
        hsvValues = new HSVValue(0,0,0);
    }

    public float getNormalizedAlpha() {
        if (alpha == null) {
            updateRGBValues();
        }

        return alpha;
    }

    protected void updateRGBValues() {
        NormalizedRGBA values = colorSensor.getNormalizedColors();
        rgbValues.setRGB((int) (values.red * 255f), (int) (values.green * 255f), (int) (values.blue * 255f));
        alpha = values.alpha;
    }

    protected void updateHSVValues() {
        if (rgbValues == null) {
            updateRGBValues();
        }

        hsvValues = rgbValues.toHSV();
    }

    public void update() {
        rgbValues = null;
        hsvValues = null;
        alpha = null;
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
