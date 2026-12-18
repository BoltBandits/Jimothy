package org.firstinspires.ftc.teamcode.studentauto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class FlowerPaths {
    // PASTE HERE: replace everything below, keeping the last class brace.
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(44, 14, 90);
    private final Pose garden = poseFactory.of(14, 14, 90);
    private final Pose entry = poseFactory.of(59, 49, 270);
    private final Pose shot = poseFactory.of(57, 125, 270);
    private final Pose flower = poseFactory.of(48, 133, 270);
    private final Pose park = poseFactory.of(14, 113, 270);

    public Path path1() {
        return Paths.curve(start, poseFactory.of(38,32,0), poseFactory.of(22,20,0), garden)
                .linear(start, garden);
    }

    public Path path2() {
        return Paths.curve(garden, poseFactory.of(30,16,0), poseFactory.of(59,32,0), entry)
                .constant(entry);
    }

    public Path path3() {
        return Paths.curve(entry, poseFactory.of(59,88,0), shot).linear(entry, shot);
    }

    public Path path4() {
        return Paths.curve(shot, poseFactory.of(53,129,0), flower).constant(flower);
    }

    public Path path5() {
        return Paths.curve(flower, poseFactory.of(52,122,0), poseFactory.of(29,117,0), park)
                .constant(park);
    }

    public Path path6() {
        return Paths.curve(shot, poseFactory.of(40,116,0), park).constant(park);
    }
}
