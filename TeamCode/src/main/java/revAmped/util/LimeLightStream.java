package revAmped.util;

import android.graphics.Bitmap;

import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.function.ContinuationResult;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.opencv.android.Utils;
import org.opencv.core.CvException;
import org.opencv.core.Mat;
import org.opencv.imgproc.Imgproc;
import org.opencv.videoio.VideoCapture;

public class LimeLightStream implements CameraStreamSource {
    VideoCapture capture;
    public LimeLightStream(){
        capture = new VideoCapture("http://172.29.0.1:5800/stream.mjpg");
    }
    @Override
    public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> continuation) {
        Mat frame = new Mat();
        capture.read(frame);
        continuation.dispatch((ContinuationResult<Consumer<Bitmap>>) consumer -> consumer.accept(convertMatToBitMap(frame)));
    }

    public Bitmap convertMatToBitMap(Mat input){
        Bitmap bmp;
        Imgproc.cvtColor(input, input,Imgproc.COLOR_BGR2RGB);
        bmp = Bitmap.createBitmap(input.cols(), input.rows(),Bitmap.Config.ARGB_8888);
        Utils.matToBitmap(input,bmp);
        return bmp;
    }
}