package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class FarSideButtOutWaitShootParkAuto {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(61.5, 132.5, 90);
    private final Pose afterShootingGoToPark = poseFactory.of(9.5029, 121.8339, 0);
    private final Pose afterShootingGoToParkControl1 = poseFactory.of(51.3974, 111.3401, 0);

    public Path afterShootingGoToPark() {
        return Paths.curve(start, afterShootingGoToParkControl1, afterShootingGoToPark).linear(start, afterShootingGoToPark);
    }
}
