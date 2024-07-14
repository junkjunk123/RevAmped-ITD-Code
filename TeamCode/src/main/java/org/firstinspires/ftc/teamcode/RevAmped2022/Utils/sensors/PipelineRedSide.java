package org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors;

import android.os.Environment;

import com.qualcomm.robotcore.util.RobotLog;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

import java.io.File;
import java.text.DecimalFormat;

public class PipelineRedSide extends OpenCvPipeline {

    public enum Position {
        LEFT,
        MIDDLE,
        RIGHT,
    }
    public Position position;
    // Drawing variables
    Scalar GRAY = new Scalar(220, 220, 220); // RGB values for gray.
    Scalar GREEN = new Scalar(0, 255, 0); // RGB values for green.
    Scalar WHITE = new Scalar(255, 255, 255); // RGB value for white
    int fontFace = Imgproc.FONT_HERSHEY_SIMPLEX;

    //left position (top left, and bottom right)
    /*
    protected Point pa1 = new Point(0, 370);
    protected Point pa2 = new Point(160, 560);

    //middle (same)
    protected Point pb1 = new Point(515, 377);
    protected Point pb2 = new Point(630, 500);

    //right
    protected Point pc1 = new Point(900, 400);
    protected Point pc2 = new Point(1050, 550);
     */
    protected Point pa1 = new Point(0, 370);
    protected Point pa2 = new Point(200, 550);

    protected Point pb1 = new Point(550, 370);
    protected Point pb2 = new Point(670, 500);

    protected Point pc1 = new Point(930, 370);
    protected Point pc2 = new Point(1100, 560);
    //Outputs
    private Mat hsvThresholdOutput = new Mat();

    DecimalFormat decimalFormat = new DecimalFormat("#");

    /**
     * This is the primary method that runs the entire pipeline and updates the outputs.
     */
    public Mat processFrame(Mat source0) {
        saveImageToSd(source0, "tmp/original.jpg");
        // Step HSV_Threshold0:
        Mat hsvThresholdInput = source0;

        double[] hsvThresholdHue = {0.0, 180.0};
        double[] hsvThresholdSaturation = {151.0, 255.0};
        double[] hsvThresholdValue = {183.0, 255.0};
        hsvThreshold(hsvThresholdInput, hsvThresholdHue, hsvThresholdSaturation, hsvThresholdValue);
        findAreaMeanValue(source0);
        return source0;
    }

    /**
     * This method is a generated getter for the output of a HSV_Threshold.
     * @return Mat output from HSV_Threshold.
     */
    public Mat hsvThresholdOutput() {
        return hsvThresholdOutput;
    }


    /**
     * Segment an image based on hue, saturation, and value ranges.
     *
     * @param input The image on which to perform the HSL threshold.
     * @param hue The min and max hue
     * @param sat The min and max saturation
     * @param val The min and max value
     */
    private void hsvThreshold(Mat input, double[] hue, double[] sat, double[] val) {
        Mat crcb = new Mat();
        Imgproc.cvtColor(input, crcb, Imgproc.COLOR_RGB2YCrCb);
        Core.extractChannel(crcb, hsvThresholdOutput, 1);
        saveImageToSd(hsvThresholdOutput,"/tmp/channel2.jpg");
        crcb.release();
    }



    private void findAreaMeanValue(Mat source0) {
        Mat left_region = hsvThresholdOutput.submat(new Rect(pa1, pa2));
        double left =  Core.mean(left_region).val[0];
        HSVData.setHsv1(left);

        Mat middle_region = hsvThresholdOutput.submat(new Rect(pb1, pb2));
        double middle = Core.mean(middle_region).val[0];
        HSVData.setHsv2(middle);

        Mat right_region = hsvThresholdOutput.submat(new Rect(pc1, pc2));
        double right = Core.mean(right_region).val[0];
        HSVData.setHsv3(right);

        double max = Math.max(Math.max(left,middle),right);
        left_region.release();
        middle_region.release();
        right_region.release();

        if (left == max) {
            position = Position.LEFT;
        } else if (middle == max) {
            position = Position.MIDDLE;
        } else {
            position = Position.RIGHT;
        }

        //Mark the area on the input image
        Imgproc.rectangle(
                source0,
                pa1,
                pa2,
                GRAY,
                10
        );
        Imgproc.rectangle(
                hsvThresholdOutput,
                pa1,
                pa2,
                GRAY,
                10
        );
        String formattedLeft = decimalFormat.format(left);
        Imgproc.putText(source0, formattedLeft, pa1,fontFace,2.5, WHITE,10);

        Imgproc.rectangle(
                source0,
                pb1,
                pb2,
                GRAY,
                10
        );
        Imgproc.rectangle(
                hsvThresholdOutput,
                pb1,
                pb2,
                GRAY,
                10
        );
        // Format the double value
        String formattedMiddle = decimalFormat.format(middle);
        Imgproc.putText(source0, formattedMiddle, pb1,fontFace,2.5, WHITE,10);


        Imgproc.rectangle(
                source0,
                pc1,
                pc2,
                GRAY,
                10
        );
        Imgproc.rectangle(
                hsvThresholdOutput,
                pc1,
                pc2,
                GRAY,
                10
        );
        String formattedRight = decimalFormat.format(right);
        Imgproc.putText(source0, formattedRight, pc1,fontFace,2.5, WHITE,10);


        // Change colors if the pipeline detected something
        if (position.equals(Position.LEFT)) {
            Imgproc.rectangle(
                    source0,
                    pa1,
                    pa2,
                    GREEN,
                    10
            );
        }
        if (position.equals(Position.MIDDLE)) {
            Imgproc.rectangle(
                    source0,
                    pb1,
                    pb2,
                    GREEN,
                    10
            );
        }
        if (position.equals(Position.RIGHT)) {
            Imgproc.rectangle(
                    source0,
                    pc1,
                    pc2,
                    GREEN,
                    10
            );
        }
        saveImageToSd(hsvThresholdOutput, "tmp/hsvThresholdOutput.jpg");
    }

    private void saveImageToSd(Mat source, String fileName) {
        //for debug purpose save processed picture and final picture to /storage/emulated/0/tmp/
        try {
            File sd = Environment.getExternalStorageDirectory();//context.getFilesDir();
            File dest2 = new File(sd, fileName);
            RobotLog.vv("ImageSavingTo:", dest2.getAbsolutePath());
            Imgcodecs.imwrite(dest2.getAbsolutePath(), source);

        } catch (Exception e) {
            RobotLog.vv("ImageSaving failed:", e.getMessage());
        }
    }

}
