package org.firstinspires.ftc.teamcode.students;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/** Reusable AprilTag camera controller for autonomous programs. */
public class CameraSystem {
    private final AprilTagProcessor aprilTags;
    private final VisionPortal visionPortal;

    public CameraSystem(HardwareMap hardwareMap) {
        WebcamName webcam = hardwareMap.get(WebcamName.class, "Webcam 1");

        aprilTags = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .build();
        aprilTags.setDecimation(1.0f);

        visionPortal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(1280, 720))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(aprilTags)
                .build();
    }

    /**
     * Returns one snapshot of the closest currently visible AprilTag.
     * Vision keeps running in the background after this class is constructed;
     * call this method whenever the current tag information is needed.
     */
    public TagInfo getTag() {
        return toTagInfo(closestTag());
    }

    /** Returns the closest currently visible blue AprilTag, or a not-found reading. */
    public TagInfo getBlueTag() {
        return toTagInfo(closestBlueTag());
    }

    /** Returns a currently visible AprilTag whose name exactly matches the target. */
    public TagInfo getTagNamed(String targetName) {
        for (AprilTagDetection detection : aprilTags.getDetections()) {
            if (detection.ftcPose == null
                    || !Double.isFinite(detection.ftcPose.range)
                    || detection.ftcPose.range <= 0.0) continue;
            TagInfo tag = toTagInfo(detection);
            if (matchesTarget(detection, tag.name, targetName)) {
                return tag;
            }
        }
        return TagInfo.none();
    }

    private boolean matchesTarget(AprilTagDetection detection, String detectedName,
                                  String targetName) {
        if (detectedName.equalsIgnoreCase(targetName)) return true;
        if (!(detection instanceof AprilTagSingleDetection)) return false;

        int id = ((AprilTagSingleDetection) detection).id;
        if (targetName.equalsIgnoreCase("RED SCORING")) {
            return id >= 30 && id <= 33;
        }
        if (targetName.equalsIgnoreCase("RED AUDIENCE")) {
            return id >= 34 && id <= 37;
        }
        if (targetName.equalsIgnoreCase("BLUE AUDIENCE")) {
            return id >= 38 && id <= 41;
        }
        if (targetName.equalsIgnoreCase("BLUE SCORING")) {
            return id >= 42 && id <= 45;
        }
        return false;
    }

    private TagInfo toTagInfo(AprilTagDetection tag) {
        if (tag == null) {
            return TagInfo.none();
        }

        String name = "unknown";
        int id = -1;
        if (tag instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single = (AprilTagSingleDetection) tag;
            id = single.id;
            if (single.metadata != null) {
                name = single.metadata.name;
            }
        } else if (tag instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) tag;
            if (cluster.metadata != null) {
                name = cluster.metadata.name;
            }
        }

        return new TagInfo(true, id, name, tag.ftcPose.range,
                tag.ftcPose.bearing, tag.ftcPose.yaw, tag.ftcPose.pitch,
                tag.ftcPose.roll, tag.ftcPose.x, tag.ftcPose.y, tag.ftcPose.z);
    }

    /** Stops the camera when the OpMode is finished. */
    public void close() {
        visionPortal.close();
    }

    private AprilTagDetection closestTag() {
        List<AprilTagDetection> detections = aprilTags.getDetections();
        AprilTagDetection closest = null;
        for (AprilTagDetection detection : detections) {
            if (detection.ftcPose != null
                    && (closest == null
                    || detection.ftcPose.range < closest.ftcPose.range)) {
                closest = detection;
            }
        }
        return closest;
    }

    private AprilTagDetection closestBlueTag() {
        AprilTagDetection closest = null;
        for (AprilTagDetection detection : aprilTags.getDetections()) {
            if (detection.ftcPose == null || !isBlue(detection)) {
                continue;
            }
            if (closest == null || detection.ftcPose.range < closest.ftcPose.range) {
                closest = detection;
            }
        }
        return closest;
    }

    private boolean isBlue(AprilTagDetection detection) {
        String name = "";
        if (detection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
            if (single.metadata != null) {
                name = single.metadata.name;
            }
        } else if (detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata != null) {
                name = cluster.metadata.name;
            }
        }
        return name.toUpperCase().contains("BLUE");
    }

    /** One immutable reading from the camera. */
    public static class TagInfo {
        public final boolean found;
        /** A single-tag ID, or -1 when the camera sees a multi-tag cluster. */
        public final int id;
        public final String name;
        public final double rangeInches;
        public final double bearingDegrees;
        public final double yawDegrees;
        public final double pitchDegrees;
        public final double rollDegrees;
        public final double xInches;
        public final double yInches;
        public final double zInches;

        private TagInfo(boolean found, int id, String name, double rangeInches,
                        double bearingDegrees, double yawDegrees, double pitchDegrees,
                        double rollDegrees, double xInches, double yInches,
                        double zInches) {
            this.found = found;
            this.id = id;
            this.name = name;
            this.rangeInches = rangeInches;
            this.bearingDegrees = bearingDegrees;
            this.yawDegrees = yawDegrees;
            this.pitchDegrees = pitchDegrees;
            this.rollDegrees = rollDegrees;
            this.xInches = xInches;
            this.yInches = yInches;
            this.zInches = zInches;
        }

        private static TagInfo none() {
            return new TagInfo(false, -1, "none", Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN);
        }

        public boolean isBlueTarget() {
            return found && name.toUpperCase().contains("BLUE");
        }
    }
}
