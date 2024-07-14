package org.firstinspires.ftc.teamcode.RevAmped2022.Utils.sensors;

import android.os.Environment;

import com.qualcomm.robotcore.util.RobotLog;

import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvPipeline;

import java.io.File;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

public class FindSingleRingPipeline extends OpenCvPipeline {


    // Working Mat variables
    Mat YCrCb = new Mat(); // This will store the whole YCrCb channel
    Mat Cb = new Mat(); // This will store the Cb Channel (part from YCrCb)
    Mat tholdMat = new Mat(); // This will store the threshold

    // Drawing variables
    Scalar GREEN = new Scalar(0, 255, 0); // RGB values for green.
    Scalar RED = new Scalar(255,0,0); // red
    Scalar BLUE = new Scalar(0,0,255);
    Scalar GRAY = new Scalar(220, 220, 220); // RGB values for gray.

    // Variables that will store the results of our pipeline
    public boolean turnLeft;
    public boolean turnRight;
    public double ringX;


    @Override
    public Mat processFrame(Mat input) {
        try {
            File sd = Environment.getExternalStorageDirectory();//context.getFilesDir();
            File dest = new File(sd, "tmp/single_ring_original.jpg");
            Imgcodecs.imwrite(dest.getAbsolutePath(), input);
        }catch (Exception e){
            RobotLog.vv("ImageSaving failed:", e.getMessage());
        }

        //crop image
        Rect rectCrop = new Rect(0, 100 ,320 , 140);
        input = input.submat(rectCrop);
        // Img processing
        Imgproc.cvtColor(input, YCrCb, Imgproc.COLOR_BGR2YUV);
        Core.extractChannel(YCrCb, Cb, 1);
        Imgproc.threshold(Cb, tholdMat, 150, 255, Imgproc.THRESH_BINARY);

        ArrayList<MatOfPoint> contours = new ArrayList<MatOfPoint>();
        Mat hirehery = new Mat();
        Imgproc.findContours(tholdMat, contours, hirehery,Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
        hirehery.release();

        //read through each contour, find largest, return largest contour (ring) Point.x
        if(contours.size() >0){
            //process points;
            double maxVal = 0;
            int maxValIdx = 0;
            //go through all contour find the largest area.
            for(int i=0;i<contours.size();i++) {
                double area = Imgproc.contourArea(contours.get(i));
                //Imgproc.drawContours(input, contours, i, BLUE, 1);
               // if(area >100 && area < 2500) {
                    Imgproc.drawContours(input, contours, i, GREEN , 1);
                    //find maxArea
                    if (maxVal < area) {
                        maxVal = area;
                        maxValIdx = i;
                    }
               // }
            }
            //found max contour area
            if(maxVal > 0) {
                //mark this area
                Imgproc.drawContours(input, contours, maxValIdx, RED , 3);
                List<Point> points = contours.get(maxValIdx).toList();
                //sort all points on the maxContour
                Collections.sort(points, new Comparator<Point>() {
                    public int compare(Point s1, Point s2) {
                        return Double.compare(s1.x, s2.x);
                    }
                });
                // left most point on this contour.
                ringX = points.get(0).x;
                //left most point < 130 turn left
                if (points.get(0).x < 140) {
                    turnLeft = true;
                }
                //right most point > 180 turn right
                if (points.get(0).x > 180) {
                    turnRight = true;
                }
                if (points.get(0).x >= 140 && points.get(0).x <= 180) {
                    turnLeft = false;
                    turnRight = false;
                }
            }
        }
        //for debug purpose save processed picture and final picture to /storage/emulated/0/tmp/
        try {
            File sd = Environment.getExternalStorageDirectory();//context.getFilesDir();
            File dest = new File(sd, "tmp/single_ring_final.jpg");
            File dest1 = new File(sd, "tmp/single_ring_thold.jpg");
            RobotLog.vv("ImageSavingTo:", dest.getAbsolutePath());
            Imgcodecs.imwrite(dest.getAbsolutePath(), input);
            Imgcodecs.imwrite(dest1.getAbsolutePath(), tholdMat);
        }catch (Exception e){
            RobotLog.vv("ImageSaving failed:", e.getMessage());
        }
        return input;
    }
}
