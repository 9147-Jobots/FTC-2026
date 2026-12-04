package org.firstinspires.ftc.teamcode.pedroPathing.nationals_paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Path definitions for Red Triple Tip Primary Autonomous (Mirrored across both X and Y axes at field center 70.75 inches).
 */
@SuppressWarnings("unused")
public class RedTripleTipPrimaryPath {

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);

    public final Pose start = poseFactory.of(80.4244, 132.1405, 270);
    private final Pose garden1 = poseFactory.of(80.42, 108, 270);
    private final Pose garden2 = poseFactory.of(132.1344, 108, 90);
    private final Pose gardenExtract = poseFactory.of(132.13, 127, 90);
    private final Pose gardenBack = poseFactory.of(132.13, 108, 90);
    private final Pose shoot1p1 = poseFactory.of(84, 115, 90);
    private final Pose shoot1p2 = poseFactory.of(84, 128, 270);
    private final Pose flower1 = poseFactory.of(112.66, 94.65, 0);
    private final Pose flowerExtract = poseFactory.of(127, 94.65, 0);
    private final Pose flowerBack = poseFactory.of(112.66, 94.87, 0);
    private final Pose shooter2p1 = poseFactory.of(84, 128, 270);
    private final Pose park1 = poseFactory.of(123, 94.8726, 270);
    private final Pose park2 = poseFactory.of(127.0371, 42.8995, 270);

    public Path garden1() {
        return Paths.line(start, garden1).linear(start, garden1);
    }

    public Path garden2() {
        return Paths.line(garden1, garden2).constant(garden2);
    }

    public Path gardenExtract() {
        return Paths.line(garden2, gardenExtract).constant(gardenExtract);
    }

    public Path gardenBack() {
        return Paths.line(gardenExtract, gardenBack).constant(gardenBack);
    }

    public Path shoot1p1() {
        return Paths.line(gardenBack, shoot1p1).constant(shoot1p1);
    }

    public Path shoot1p2() {
        return Paths.line(shoot1p1, shoot1p2).constant(shoot1p2);
    }

    public Path flower1() {
        return Paths.line(shoot1p2, flower1).constant(flower1);
    }

    public Path flowerExtract() {
        return Paths.line(flower1, flowerExtract).constant(flowerExtract);
    }

    public Path flowerBack() {
        return Paths.line(flowerExtract, flowerBack).constant(flowerBack);
    }

    public Path shooter2p1() {
        return Paths.line(flowerBack, shooter2p1).constant(shooter2p1);
    }

    public Path park1() {
        return Paths.line(shooter2p1, park1).constant(park1);
    }

    public Path park2() {
        return Paths.line(park1, park2).constant(park2);
    }
}
