package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "Chicken", group = "Test")
//@Disabled
public class Buzzy extends OpMode {

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private DcMotor transferMotor = null; // configured as "intakeMotor" on the robot
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private VoltageSensor batteryVoltageSensor = null;
    private boolean lastShootPressed = false;

    // IMU member variable for Field-Oriented Control
    private IMU imu = null;


    //2800 ticks/sec = 6000 rpm
    // Velocity Conversion Formulas (for 28 ticks/rev motor):
    // Target Velocity (ticks/sec) = (RPM * TicksPerRev) / 60  ==>  RPM * (28 / 60) == RPM * 0.4667
    // RPM = (Target Velocity * 60) / TicksPerRev              ==>  Velocity * (60 / 28) == Velocity * 2.1429
    public final int LAUNCHER_TARGET_VELOCITY = 1325; // 2678 RPM
    // Hysteresis band for "ready to launch":
    //  - becomes ready once velocity reaches LAUNCHER_MIN_VELOCITY
    //  - stays ready until velocity drops below LAUNCHER_DROPOUT_VELOCITY
    // The gap between them stops the transfer from chattering on/off when the
    // flywheel hovers near a single threshold.
    public final int LAUNCHER_MIN_VELOCITY = 1305; // 2796 RPM
    public final int LAUNCHER_DROPOUT_VELOCITY = 1290; // 2679 RPM
    private boolean launcherReady = false;

    // How far the right trigger must be pulled to count as "shoot"
    // (0.0 = released, 1.0 = fully pulled)
    public static final double SHOOT_TRIGGER_THRESHOLD = 0.5;
    // Transfer motor power used to feed pieces into the launcher once it is at speed
    public static final double TRANSFER_POWER = 1.0;

    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    double intakePower;

    @Override
    public void init() {

        leftFrontDrive = hardwareMap.get(DcMotor.class, "fl");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "fr");
        leftBackDrive = hardwareMap.get(DcMotor.class, "bl");
        rightBackDrive = hardwareMap.get(DcMotor.class, "br");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transferMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hardwareMap.get(CRServo.class, "leftIntakeServo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "rightIntakeServo");
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        /*
         * Initialize the IMU.
         * Adjust LogoFacingDirection and UsbFacingDirection below to match
         * how your Control Hub or Expansion Hub is mounted on the robot chassis!
         */
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(parameters);
        imu.resetYaw();

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        transferMotor.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void init_loop() {
    }

    @Override
    public void start() {
    }

    @Override
    public void loop() {

        /*
         * Pressing Options (or Back on Xbox/F310) resets the zero heading to whichever
         * direction the robot is currently facing. Useful if the IMU drifts during a match.
         */
        if (gamepad1.options) {
            imu.resetYaw();
        }

        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        // A = intake, B = outtake (transferMotor is NOT run here)
        if (gamepad1.a) {
            intakePower = 1.0;
        } else if (gamepad1.b) {
            intakePower = -1.0;
        } else {
            intakePower = 0.0;
        }

        // Right trigger = shoot. Runs the transfer motor once the launcher is at speed.
        launch();

        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);

        telemetry.addData("Motors", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        if (batteryVoltageSensor != null) {
            telemetry.addData("Voltage", "%.2f V", batteryVoltageSensor.getVoltage());
        }
        telemetry.addData("Launcher", "Vel: %.0f, Ready: %b", launcher.getVelocity(), isReadyToLaunch());
        telemetry.addData("Heading", "%.1f deg", Math.toDegrees(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)));
        telemetry.addData("Shoot trigger", "%.2f", gamepad1.right_trigger);
        telemetry.addData("Transfer", "%.2f", transferMotor.getPower());
    }

    @Override
    public void stop() {
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        // Read current robot heading in radians from the IMU
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double rotX = strafe * Math.cos(-botHeading) - forward * Math.sin(-botHeading);
        double rotY = strafe * Math.sin(-botHeading) + forward * Math.cos(-botHeading);

        // Denominator normalizes motor powers to maximum of 1.0
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rotate), 1.0);

        leftFrontPower  = (rotY + rotX + rotate) / denominator;
        leftBackPower   = (rotY - rotX + rotate) / denominator;
        rightFrontPower = (rotY - rotX - rotate) / denominator;
        rightBackPower  = (rotY + rotX - rotate) / denominator;

        leftFrontDrive.setPower(leftFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightFrontDrive.setPower(rightFrontPower);
        rightBackDrive.setPower(rightBackPower);
    }

        // Rotate drive vector counter to robot's heading to make control Field-Oriented

    boolean isReadyToLaunch() {
        return launcherReady;
    }

    // Call once per loop. Latches ready on at LAUNCHER_MIN_VELOCITY and only
    // releases below LAUNCHER_DROPOUT_VELOCITY (or when the launcher is off).
    void updateLauncherReady(boolean shootPressed) {
        double currentVel = launcher.getVelocity();
        if (!shootPressed) {
            launcherReady = false;
        } else if (!launcherReady && currentVel >= LAUNCHER_MIN_VELOCITY) {
            launcherReady = true;
        } else if (launcherReady && currentVel < LAUNCHER_DROPOUT_VELOCITY) {
            launcherReady = false;
        }
    }

    void launch() {
        boolean shootPressed = gamepad1.right_trigger > SHOOT_TRIGGER_THRESHOLD;

        // On rising edge of the shoot trigger (right when driver starts a launch):
        // Sample clean resting battery voltage and update PIDF coefficients ONCE.
        if (shootPressed && !lastShootPressed && batteryVoltageSensor != null) {
            double restVoltage = batteryVoltageSensor.getVoltage();
            if (restVoltage > 0) {
                double nominalVoltage = 13.0; // Standard nominal FTC battery voltage
                double baseF = 13;
                double compensatedF = baseF * (nominalVoltage / restVoltage);

                launcher.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER, 
                    new PIDFCoefficients(40, 0, 0, compensatedF)
                );
            }
        }
        lastShootPressed = shootPressed;

        if (shootPressed) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        } else {
            launcher.setVelocity(0);
        }
        updateLauncherReady(shootPressed);

        // Left trigger = manual transfer override (feeds even if the launcher isn't at speed)
        boolean manualTransfer = gamepad1.left_trigger > SHOOT_TRIGGER_THRESHOLD;

        // Transfer runs automatically while shooting at a valid speed, or manually on left trigger
        if ((shootPressed && isReadyToLaunch()) || manualTransfer) {
            transferMotor.setPower(TRANSFER_POWER);
        } else {
            transferMotor.setPower(0);
        }
    }
}