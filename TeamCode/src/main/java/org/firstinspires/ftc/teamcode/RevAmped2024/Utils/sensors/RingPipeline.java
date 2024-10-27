package org.firstinspires.ftc.teamcode.RevAmped2024.Utils.sensors;

import android.os.Environment;

import com.qualcomm.robotcore.util.RobotLog;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Scalar;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

import java.io.File;

// Pipeline class
public class RingPipeline extends OpenCvPipeline {

    // CONSTANTS
    final int  X_LEFT = 116;
    final int X_RIGHT = 159;
    final int Y_UP = 140;
    final int Y_MIDDLE = 160;
    final int Y_DOWN = 167;

    // Working Mat variables
    Mat YCrCb = new Mat(); // This will store the whole YCrCb channel
    Mat Cb = new Mat(); // This will store the Cb Channel (part from YCrCb)
    Mat tholdMat = new Mat(); // This will store the threshold

    // Drawing variables
    Scalar GRAY = new Scalar(220, 220, 220); // RGB values for gray.
    Scalar GREEN = new Scalar(0, 255, 0); // RGB values for green.

    // Variables that will store the results of our pipeline
    public boolean ring1;
    public boolean ring4;

    // Space which we will annalise data
    public Point BigSquare1 = new Point(X_LEFT, Y_UP);
    public Point BigSquare2 = new Point(X_RIGHT, Y_DOWN);

    public Point SmallSquare1 = new Point(X_LEFT, Y_MIDDLE);
    public Point SmallSquare2 = new Point(X_RIGHT, Y_DOWN);

    @Override
    public Mat processFrame(Mat input) {

        // Img processing
        Imgproc.cvtColor(input, YCrCb, Imgproc.COLOR_BGR2YUV);
        Core.extractChannel(YCrCb, Cb, 1);
        Imgproc.threshold(Cb, tholdMat, 150, 255, Imgproc.THRESH_BINARY_INV);

        // Drawing Points
        int BigSquarePointX = (int) ((BigSquare1.x + BigSquare2.x) / 2);
        int BigSquarePointY = (int) ((BigSquare1.y + SmallSquare1.y) / 2);

        int SmallSquarePointX = (int) ((SmallSquare1.x + SmallSquare2.x) / 2);
        int SmallSquarePointY = (int) ((SmallSquare1.y + SmallSquare2.y) / 2);

        // Point BigSquarePoint = new Point((int)((BigSquare1.x + BigSqare2.x) / 2),(int)((BigSquare1.y + SmallSquare1.y) / 2));
        // Point SmallSquarePoint = new Point((int)((SmallSquare1.x + SmallSquare2.x) / 2),(int)((SmallSquare1.y + SmallSquare2.y) / 2));

        double[] bigSquarePointValues = tholdMat.get(BigSquarePointY, BigSquarePointX);
        double[] smallSquarePointValues = tholdMat.get(SmallSquarePointY, SmallSquarePointX);

        ring4 = ((int) bigSquarePointValues[0]) ==0 ? true:false;
        ring1 = ((int) smallSquarePointValues[0]) ==0 ? true:false;

        //Mark the area on the input image
        // Big Square
        Imgproc.rectangle(
                input,
                BigSquare1,
                BigSquare2,
                GRAY,
                1
        );

        // Small Square
        Imgproc.rectangle(
                input,
                SmallSquare1,
                SmallSquare2,
                GRAY,
                1
        );

        // Big Square Point
        Imgproc.circle(
                input,
                new Point(BigSquarePointX, BigSquarePointY),
                2,
                GRAY,
                1
        );

        // Small Square Point
        Imgproc.circle(
                input,
                new Point(SmallSquarePointX, SmallSquarePointY),
                2,
                GRAY,
                1
        );

        // Change colors if the pipeline detected something

        if (ring1 && ring4) {
            Imgproc.rectangle(
                    input,
                    BigSquare1,
                    BigSquare2,
                    GREEN,
                    1
            );
            Imgproc.circle(
                    input,
                    new Point(BigSquarePointX, BigSquarePointY),
                    2,
                    GREEN,
                    1
            );
        }
        if (ring1) {
            Imgproc.rectangle(
                    input,
                    SmallSquare1,
                    SmallSquare2,
                    GREEN,
                    1
            );
            Imgproc.circle(
                    input,
                    new Point(SmallSquarePointX, SmallSquarePointY),
                    2,
                    GREEN,
                    1
            );
        }
        //for debug purpose save processed picture and final picture to /storage/emulated/0/tmp/
        try {
            File sd = Environment.getExternalStorageDirectory();//context.getFilesDir();
            File dest2 = new File(sd, "tmp/stack_thold.jpg");
            File dest3 = new File(sd, "tmp/stack_final.jpg");
            RobotLog.vv("ImageSavingTo:", dest2.getAbsolutePath());
            Imgcodecs.imwrite(dest2.getAbsolutePath(), tholdMat);
            Imgcodecs.imwrite(dest3.getAbsolutePath(), input);
        }catch (Exception e){
            RobotLog.vv("ImageSaving failed:", e.getMessage());
        }
        return input;
    }
}