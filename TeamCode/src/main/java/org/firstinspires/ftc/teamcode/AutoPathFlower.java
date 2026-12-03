package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.*;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@Autonomous(name = "AutoPathFlower", group = "Autonomous")
public class AutoPathFlower extends LinearOpMode {

    private Follower follower;

    // Hardware Members (Buzzy Setup)
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private DcMotor transferMotor = null; // configured as "intakeMotor" on the robot
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private Servo rightServoRamp = null;
    private Servo leftServoRamp = null;
    private VoltageSensor batteryVoltageSensor = null;

    // Vision Members (Limelight & AprilTag)
    private Limelight3A limelight = null;
    private AprilTagProcessor aprilTag = null;
    private VisionPortal visionPortal = null;

    // Launcher Constants
    public static final int LAUNCHER_TARGET_VELOCITY = 1250; // 2678 RPM

    // Ramp Extension Servo Positions (0.0-1.0 of servo range).
    // goBILDA 300-degree servo: 0.0 = 0 degrees (stowed), 90/300 = 0.3 = 90 degrees (deployed).
    public static final double RAMP_STOWED_POSITION = 0.0;
    public static final double RAMP_DEPLOYED_POSITION = 0.3;

    // Pedro Pathing Pose Definitions
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.5, 9, 270);
    private final Pose point11StartDeployFlowerSpot = poseFactory.of(22.7279, 46.5, 180);
    private final Pose point22HeadingIntoFlower = poseFactory.of(12.4139, 46.5, 180);
    private final Pose point33BackingOutOfFlower = poseFactory.of(23.5, 46.5, 180);
    private final Pose checkForTagsStart = poseFactory.of(23.5, 46.5, 180);
    private final Pose checkForTags = poseFactory.of(60.0673, 13.3969, 270);
    private final Pose point54FlowerGoToFarShotStart = poseFactory.of(60.0673, 13.3969, 270);
    private final Pose point54FlowerGoToFarShot = poseFactory.of(60, 132, 87);
    private final Pose point54FlowerGoToFarShotControl1 = poseFactory.of(16.7295, 23.926, 0);
    private final Pose point54FlowerGoToFarShotControl2 = poseFactory.of(16.1688, 120.7517, 0);
    private final Pose point54FlowerGoToFarShotControl3 = poseFactory.of(26.6364, 85.4234, 0);
    private final Pose point54FlowerGoToFarShotControl4 = poseFactory.of(63.2731, 126.5462, 0);
    private final Pose point65LineUp2ndFlowerStart = poseFactory.of(60, 132, 88);
    private final Pose point65LineUp2ndFlower = poseFactory.of(46.9421, 115.8783, 90);
    private final Pose point76IntoFlower = poseFactory.of(47.0666, 130.01, 90);
    private final Pose point87BackUpAndBackToFarShotStart = poseFactory.of(47.0666, 130.01, 90);
    private final Pose point87BackUpAndBackToFarShot = poseFactory.of(60, 132, 87);
    private final Pose point87BackUpAndBackToFarShotControl1 = poseFactory.of(52.8055, 113.6486, 0);
    private final Pose point98GoToParkStart = poseFactory.of(60, 132, 88);
    private final Pose point98GoToPark = poseFactory.of(9.859, 120.5627, 0);
    private final Pose point98GoToParkControl1 = poseFactory.of(51.6839, 111.9663, 0);

    /**
     * Builds the Autonomous Ivy Command Structure.
     */
    public Command autoRoutine() {
        Command shootIfTagSeen = conditional(
                this::seesAprilTag,
                sequential(
                        instant(() -> {
                            startLauncher();
                            startTransfer();
                        }),
                        waitMs(2000),
                        instant(this::stopFullShooting)
                ),
                instant(() -> {}) // No-op if no AprilTags seen
        );

        return sequential(
                // 0. Shoot preload: ramp up the launcher for 1.5 sec, then run transfer to shoot
                instant(this::startLauncher),
                waitMs(1500),
                instant(this::startTransfer),
                waitMs(2000),
                instant(this::stopFullShooting),

                // 1. Drive to the first flower with the intake running
                parallel(
                        follow(follower, path11StartDeployFlowerSpot())
                ),
                instant(this::startIntake),


                // 2. Deploy ramp, drive into the flower, pause to collect, back out, then stow ramp
                instant(this::deployRamp),
                follow(follower, path22HeadingIntoFlower()),
                waitMs(1000),
                follow(follower, path33BackingOutOfFlower()),
                instant(this::stowRamp),

                // 3. Stop intake, spin up launcher, and drive to check for tags
                instant(this::stopIntake),
                instant(this::startLauncher),
                follow(follower, checkForTags()),

                // Wait 1 second at the end of checkForTags pose
                waitMs(1000),

                // If Limelight/AprilTag sees tags, run launcher & transfer for 2 sec
                shootIfTagSeen,
                instant(this::stopFullShooting),

                // 4. Drive to the far shot, spinning up the launcher on the way, then shoot
                parallel(
                        instant(this::startLauncher),
                        follow(follower, path54FlowerGoToFarShot())
                ),
                instant(this::startTransfer),
                waitMs(2000),
                instant(this::stopFullShooting),

                // 5. Line up on the 2nd flower and drive into it with intake running
                follow(follower, path65LineUp2ndFlower()),
                instant(this::deployRamp),
                instant(this::startIntake),
                follow(follower, path76IntoFlower()),
                waitMs(1000),

                // 6. Back up to the far shot and shoot
                instant(this::stopIntake),
                parallel(
                        instant(this::startLauncher),
                        follow(follower, path87BackUpAndBackToFarShot())
                ),
                instant(this::stowRamp),
                instant(this::startTransfer),
                waitMs(2000),
                instant(this::stopFullShooting),

                // 7. Park
                follow(follower, path98GoToPark()),

                // Final cleanup
                instant(() -> {
                    stopFullShooting();
                    stopIntake();
                })
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        // Hardware initialization (Buzzy Setup & Vision)
        initHardware();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();


        // Save start pose to PoseStorage immediately on init
        PoseStorage.lastPose = start;

        telemetry.addData("Status", "Initialized AutoPathFlower");
        telemetry.update();

        waitForStart();

        // Schedule Ivy autonomous command sequence
        Scheduler.schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            // Save every loop so TeleOp gets a recent pose even if auto is stopped early.
            // Skip readings taken while stopping: once stop is requested the OpMode thread is
            // interrupted and the Pinpoint's I2C read can come back as all zeros.
            Pose current = follower.pose();
            if (!isStopRequested() && isPlausiblePose(current, PoseStorage.lastPose)) {
                PoseStorage.lastPose = current;
            }

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("AprilTags Seen", seesAprilTag());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        // Don't save again here: the loop already stored the last good pose, and a read made
        // after stop can be all zeros.

        // Log what was handed to TeleOp (visible in logcat as "PoseStorage").
        android.util.Log.i("PoseStorage", "Auto saved pose: " + PoseStorage.lastPose);

        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    // ----------------------------------------------------------------------------------
    // HARDWARE HELPER METHODS
    // ----------------------------------------------------------------------------------

    private void initHardware() {
        // Each device gets its own try/catch so one missing device can't
        // prevent the others (e.g. the launcher) from initializing.
        try {
            intake = hardwareMap.get(DcMotor.class, "intake");
            intake.setZeroPowerBehavior(BRAKE);
        } catch (Exception e) {
            intake = null;
            telemetry.addData("Hardware Warning", "'intake' missing from config");
        }

        try {
            transferMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
            transferMotor.setZeroPowerBehavior(BRAKE);
            transferMotor.setPower(0);
        } catch (Exception e) {
            transferMotor = null;
            telemetry.addData("Hardware Warning", "'intakeMotor' (transfer) missing from config");
        }

        try {
            launcher = hardwareMap.get(DcMotorEx.class, "launcher");
            launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
        } catch (Exception e) {
            launcher = null;
            telemetry.addData("Hardware Warning", "'launcher' missing from config");
        }

        try {
            leftIntakeServo = hardwareMap.get(CRServo.class, "leftIntakeServo");
            leftIntakeServo.setPower(0);
        } catch (Exception e) {
            leftIntakeServo = null;
            telemetry.addData("Hardware Warning", "'leftIntakeServo' missing from config");
        }

        try {
            rightIntakeServo = hardwareMap.get(CRServo.class, "rightIntakeServo");
            rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
            rightIntakeServo.setPower(0);
        } catch (Exception e) {
            rightIntakeServo = null;
            telemetry.addData("Hardware Warning", "'rightIntakeServo' missing from config");
        }

        // Dummy servo (no longer physically on the robot) -- optional, no warning if absent.
        try {
            windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
            windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);
            windmillServo.setPower(0);
        } catch (Exception e) {
            windmillServo = null;
        }

        // Ramp extension servos: start stowed (0 degrees).
        // The left servo is mirrored on the robot, so it is reversed so both use the same positions.
        try {
            rightServoRamp = hardwareMap.get(Servo.class, "rightServoRamp");
            rightServoRamp.setPosition(RAMP_STOWED_POSITION);
        } catch (Exception e) {
            rightServoRamp = null;
            telemetry.addData("Hardware Warning", "'rightServoRamp' missing from config");
        }

        try {
            leftServoRamp = hardwareMap.get(Servo.class, "leftServoRamp");
            leftServoRamp.setDirection(Servo.Direction.REVERSE);
            leftServoRamp.setPosition(RAMP_STOWED_POSITION);
        } catch (Exception e) {
            leftServoRamp = null;
            telemetry.addData("Hardware Warning", "'leftServoRamp' missing from config");
        }

        try {
            batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
        } catch (Exception e) {
            batteryVoltageSensor = null;
        }

        // Initialize Limelight or VisionPortal AprilTag detector
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        if (limelight == null) {
            try {
                aprilTag = new AprilTagProcessor.Builder().build();
                visionPortal = new VisionPortal.Builder()
                        .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                        .addProcessor(aprilTag)
                        .build();
            } catch (Exception e) {
                aprilTag = null;
                visionPortal = null;
            }
        }
    }

    // Rejects bad odometry reads: NaN, an exact (0,0,0) (a zeroed I2C read; real readings are never
    // exactly zero), or a jump of more than 12 inches since the last saved pose (impossible in one loop).
    private boolean isPlausiblePose(Pose p, Pose previous) {
        if (p == null || Double.isNaN(p.x()) || Double.isNaN(p.y()) || Double.isNaN(p.heading())) {
            return false;
        }
        if (p.x() == 0 && p.y() == 0 && p.heading() == 0) {
            return false;
        }
        return previous == null || Math.hypot(p.x() - previous.x(), p.y() - previous.y()) < 12.0;
    }

    private boolean seesAprilTag() {
        if (limelight != null) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid() && !result.getFiducialResults().isEmpty()) {
                return true;
            }
        }
        if (aprilTag != null) {
            List<AprilTagDetection> currentDetections = aprilTag.getDetections();
            return !currentDetections.isEmpty();
        }
        return false;
    }

    private void startLauncher() {
        if (launcher != null) {
            if (batteryVoltageSensor != null) {
                double restVoltage = batteryVoltageSensor.getVoltage();
                if (restVoltage > 0) {
                    double compensatedF = 13 * (13.0 / restVoltage);
                    launcher.setPIDFCoefficients(
                            DcMotor.RunMode.RUN_USING_ENCODER,
                            new PIDFCoefficients(40, 0, 0, compensatedF)
                    );
                }
            }
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        }
    }

    private void stopLauncher() {
        if (launcher != null) {
            launcher.setVelocity(0);
        }
    }

    private void startIntake() {
        if (intake != null) intake.setPower(1.0);
        if (leftIntakeServo != null) leftIntakeServo.setPower(1.0);
        if (rightIntakeServo != null) rightIntakeServo.setPower(1.0);
    }

    private void stopIntake() {
        if (intake != null) intake.setPower(0);
        if (leftIntakeServo != null) leftIntakeServo.setPower(0);
        if (rightIntakeServo != null) rightIntakeServo.setPower(0);
    }

    private void startTransfer() {
        if (windmillServo != null) windmillServo.setPower(1.0);
        if (transferMotor != null) transferMotor.setPower(1.0);
    }

    private void stopTransfer() {
        if (windmillServo != null) windmillServo.setPower(0);
        if (transferMotor != null) transferMotor.setPower(0);
    }

    private void stopFullShooting() {
        stopLauncher();
        stopTransfer();
    }

    // Moves the ramp extension out to 90 degrees.
    private void deployRamp() {
        if (rightServoRamp != null) rightServoRamp.setPosition(RAMP_DEPLOYED_POSITION);
        if (leftServoRamp != null) leftServoRamp.setPosition(RAMP_DEPLOYED_POSITION);
    }

    // Moves the ramp extension back to 0 degrees.
    private void stowRamp() {
        if (rightServoRamp != null) rightServoRamp.setPosition(RAMP_STOWED_POSITION);
        if (leftServoRamp != null) leftServoRamp.setPosition(RAMP_STOWED_POSITION);
    }

    // ----------------------------------------------------------------------------------
    // PEDRO PATH DEFINITIONS
    // ----------------------------------------------------------------------------------

    public Path path11StartDeployFlowerSpot() {
        return Paths.line(start, point11StartDeployFlowerSpot).linear(start, point11StartDeployFlowerSpot);
    }

    public Path path22HeadingIntoFlower() {
        return Paths.line(point11StartDeployFlowerSpot, point22HeadingIntoFlower).tangent();
    }

    public Path path33BackingOutOfFlower() {
        return Paths.line(point22HeadingIntoFlower, point33BackingOutOfFlower).reverseTangent();
    }

    public Path checkForTags() {
        return Paths.line(checkForTagsStart, checkForTags).linear(checkForTagsStart, checkForTags);
    }

    public Path path54FlowerGoToFarShot() {
        return Paths.curve(point54FlowerGoToFarShotStart, point54FlowerGoToFarShotControl1, point54FlowerGoToFarShotControl2, point54FlowerGoToFarShotControl3, point54FlowerGoToFarShotControl4, point54FlowerGoToFarShot).linear(point54FlowerGoToFarShotStart, point54FlowerGoToFarShot);
    }

    public Path path65LineUp2ndFlower() {
        return Paths.line(point65LineUp2ndFlowerStart, point65LineUp2ndFlower).linear(point65LineUp2ndFlowerStart, point65LineUp2ndFlower);
    }

    public Path path76IntoFlower() {
        return Paths.line(point65LineUp2ndFlower, point76IntoFlower).constant(point76IntoFlower);
    }

    public Path path87BackUpAndBackToFarShot() {
        return Paths.curve(point87BackUpAndBackToFarShotStart, point87BackUpAndBackToFarShotControl1, point87BackUpAndBackToFarShot).linear(point87BackUpAndBackToFarShotStart, point87BackUpAndBackToFarShot);
    }

    public Path path98GoToPark() {
        return Paths.curve(point98GoToParkStart, point98GoToParkControl1, point98GoToPark).linear(point98GoToParkStart, point98GoToPark);
    }
}
