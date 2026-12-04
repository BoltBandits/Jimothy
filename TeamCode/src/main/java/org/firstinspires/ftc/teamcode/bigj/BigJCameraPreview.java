package org.firstinspires.ftc.teamcode.bigj;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

/** Opens Big J's webcam without initializing any mechanisms. */
@TeleOp(name = "Big J Camera Preview", group = "Big J Tests")
public class BigJCameraPreview extends LinearOpMode {
    private static final String CAMERA_NAME = "Webcam 1";
    private static final Size CAMERA_RESOLUTION = new Size(1280, 720);

    @Override
    public void runOpMode() {
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, CAMERA_NAME);
        if (webcam == null) {
            telemetry.addData("Webcam", "Connect and configure the camera as " + CAMERA_NAME);
            telemetry.update();
            waitForStart();
            return;
        }

        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(CAMERA_RESOLUTION)
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(true)
                .setAutoStopLiveView(false)
                .build();
        try {
            while (!isStopRequested()) {
                telemetry.addData("Webcam", portal.getCameraState());
                telemetry.addData("Capture resolution", CAMERA_RESOLUTION);
                telemetry.addLine("In INIT, open the Driver Station menu and select Camera Stream.");
                telemetry.update();
                sleep(100);
            }
        } finally {
            portal.close();
        }
    }
}
