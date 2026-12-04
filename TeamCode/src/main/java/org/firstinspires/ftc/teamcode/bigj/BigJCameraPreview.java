package org.firstinspires.ftc.teamcode.bigj;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;

/** Opens Big J's webcam without initializing any mechanisms. */
@TeleOp(name = "Big J Camera Preview", group = "Big J Tests")
public class BigJCameraPreview extends LinearOpMode {
    private static final String CAMERA_NAME = "Webcam 1";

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
                .enableLiveView(true)
                .setAutoStopLiveView(false)
                .build();
        try {
            while (!isStopRequested()) {
                telemetry.addData("Webcam", portal.getCameraState());
                telemetry.addLine("In INIT, open the Driver Station menu and select Camera Stream.");
                telemetry.update();
                sleep(100);
            }
        } finally {
            portal.close();
        }
    }
}
