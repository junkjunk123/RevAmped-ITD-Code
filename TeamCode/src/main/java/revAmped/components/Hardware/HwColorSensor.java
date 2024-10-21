package revAmped.components.Hardware;

import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import revAmped.components.MathUtil.HSVValue;
import revAmped.components.MathUtil.RGBValue;

public class HwColorSensor extends HwDevice {
    private ColorSensor colorSensor;
    private volatile RGBValue rgbValues;
    private volatile HSVValue hsvValues;
    private volatile boolean running;
    private boolean useHSV = true;

    public HwColorSensor(HardwareMap hardwareMap, String id) {
        this(hardwareMap, id, false);
    }

    public HwColorSensor(HardwareMap hardwareMap, String id, boolean starton) {
        this(hardwareMap, id, starton, false);
    }

    public HwColorSensor(HardwareMap hardwareMap, String id, boolean starton, boolean useHSV) {
        super(id);
        colorSensor = hardwareMap.get(ColorSensor.class, id);
        rgbValues = new RGBValue(0,0,0);
        hsvValues = new HSVValue(0,0,0);
        running = starton;
        this.useHSV = useHSV;
    }

    public int getAlpha() {
        return colorSensor.alpha();
    }

    protected void updateRGBValues() {
        rgbValues.setRGB(colorSensor.red(), colorSensor.green(), colorSensor.blue());
    }

    protected void updateHSVValues() {
        hsvValues.setHSV(rgbValues.toHSV().getH(), rgbValues.toHSV().getS(), rgbValues.toHSV().getV());
    }

    public boolean isRunning() {
        return running;
    }

    public void run (boolean useHSV) {
        running = true;
        this.useHSV = useHSV;
    }

    public void update() {
        updateRGBValues();

        if (useHSV) {
            updateHSVValues();
        }
    }

    public HSVValue getHSVValues() {
        return hsvValues;
    }

    public RGBValue getRGBValues() {
        return rgbValues;
    }

    public void setRunning(boolean running) {
        this.running = running;
    }

    public boolean usingHSV () {
        return useHSV;
    }

    public void setUseHSV(boolean useHSV) {
        this.useHSV = useHSV;
    }

    public void setRunning(boolean running, boolean useHSV) {
        this.running = running;
        this.useHSV = useHSV;
    }
}
