package org.firstinspires.ftc.teamcode.pedroPathing.nationals_paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Path definitions for Red Double Descore Autonomous (Mirrored across both X and Y axes at field center 70.75 inches).
 */
@SuppressWarnings("unused")
public class RedDoubleDescorePath {

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75).mirrorY(70.75);

    public final Pose start = poseFactory.of(80.4244, 132.1405, 270);
    private final Pose descore1p1 = poseFactory.of(112.4898, 94.873, 0);
    private final Pose descore1Extract = poseFactory.of(127, 94, 0);
    private final Pose descore1Back = poseFactory.of(112.6558, 94.6549, 0);
    private final Pose shootPrep1 = poseFactory.of(112.66, 107.7967, 90);
    private final Pose shootPrep2 = poseFactory.of(80.5, 124, 90);
    private final Pose shootPrep3 = poseFactory.of(80.5, 19, 90);
    private final Pose descore2p1 = poseFactory.of(95, 28.9, 270);
    private final Pose descore2Extract = poseFactory.of(95, 12.5, 270);
    private final Pose descore2Back = poseFactory.of(95, 28.9, -90);
    private final Pose shootPrep2p1Start = poseFactory.of(95, 28.9, 270);
    private final Pose shootPrep2p1 = poseFactory.of(81.76, 19, 90);
    private final Pose park = poseFactory.of(127.2907, 19.0884, 90);

    public Path descore1p1() {
        return Paths.line(start, descore1p1).linear(start, descore1p1);
    }

    public Path descore1Extract() {
        return Paths.line(descore1p1, descore1Extract).constant(descore1Extract);
    }

    public Path descore1Back() {
        return Paths.line(descore1Extract, descore1Back).constant(descore1Back);
    }

    public Path shootPrep1() {
        return Paths.line(descore1Back, shootPrep1).constant(shootPrep1);
    }

    public Path shootPrep2() {
        return Paths.line(shootPrep1, shootPrep2).constant(shootPrep2);
    }

    public Path shootPrep3() {
        return Paths.line(shootPrep2, shootPrep3).constant(shootPrep3);
    }

    public Path descore2p1() {
        return Paths.line(shootPrep3, descore2p1).constant(descore2p1);
    }

    public Path descore2Extract() {
        return Paths.line(descore2p1, descore2Extract).constant(descore2Extract);
    }

    public Path descore2Back() {
        return Paths.line(descore2Extract, descore2Back).reverseTangent();
    }

    public Path shootPrep2p1() {
        return Paths.line(shootPrep2p1Start, shootPrep2p1).linear(shootPrep2p1Start, shootPrep2p1);
    }

    public Path park() {
        return Paths.line(shootPrep2p1, park).constant(park);
    }
}
