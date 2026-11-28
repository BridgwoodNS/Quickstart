package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose startdrivetoshootspot = poseFactory.of(34.7624, 10.9925, 240);
    private final Pose startdrivetoshootspotControl1 = poseFactory.of(53.1479, 14.8162, 0);
    private final Pose grabballsonfloor = poseFactory.of(8.6233, 7.1566, -102.5746);
    private final Pose grabballsonfloorControl1 = poseFactory.of(11.6241, 20.6092, 0);
    private final Pose backup = poseFactory.of(8.3207, 26.2561, -89.0921);
    private final Pose goBackForMissedBalls = poseFactory.of(7.6015, 8.0187, -92.2583);
    private final Pose checkHiveTiltStart = poseFactory.of(7.6015, 8.0187, -90);
    private final Pose checkHiveTilt = poseFactory.of(52.6048, 14.0559, -90);
    private final Pose goOtherSide = poseFactory.of(19.3481, 102.3697, -80.7945);
    private final Pose goOtherSideControl1 = poseFactory.of(27.0182, 55.0417, 0);
    private final Pose lineUpToShootOtherSideStart = poseFactory.of(19.3481, 102.3697, -88);
    private final Pose lineUpToShootOtherSide = poseFactory.of(59.0638, 130.9621, 90);
    private final Pose goToParkStart = poseFactory.of(59.0638, 130.9621, 90);
    private final Pose goToPark = poseFactory.of(8.1217, 120.2887, 0);
    private final Pose goToParkControl1 = poseFactory.of(48.6328, 111.7171, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, startdrivetoshootspot()),
                follow(follower, grabballsonfloor()),
                follow(follower, backup()),
                follow(follower, goBackForMissedBalls()),
                follow(follower, checkHiveTilt()),
                follow(follower, goOtherSide()),
                follow(follower, lineUpToShootOtherSide()),
                follow(follower, goToPark())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path startdrivetoshootspot() {
        return Paths.curve(start, startdrivetoshootspotControl1, startdrivetoshootspot).linear(start, startdrivetoshootspot);
    }

    public Path grabballsonfloor() {
        return Paths.curve(startdrivetoshootspot, grabballsonfloorControl1, grabballsonfloor).tangent();
    }

    public Path backup() {
        return Paths.line(grabballsonfloor, backup).reverseTangent();
    }

    public Path goBackForMissedBalls() {
        return Paths.line(backup, goBackForMissedBalls).tangent();
    }

    public Path checkHiveTilt() {
        return Paths.line(checkHiveTiltStart, checkHiveTilt).linear(checkHiveTiltStart, checkHiveTilt);
    }

    public Path goOtherSide() {
        return Paths.curve(checkHiveTilt, goOtherSideControl1, goOtherSide).reverseTangent();
    }

    public Path lineUpToShootOtherSide() {
        return Paths.line(lineUpToShootOtherSideStart, lineUpToShootOtherSide).linear(lineUpToShootOtherSideStart, lineUpToShootOtherSide);
    }

    public Path goToPark() {
        return Paths.curve(goToParkStart, goToParkControl1, goToPark).linear(goToParkStart, goToPark);
    }
}
