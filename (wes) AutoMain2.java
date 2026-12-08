package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "AutoMain2", group = "Autonomous")
public class AutoMain2 extends LinearOpMode {

    // Drive Motors
    private DcMotorEx frontLeft, frontRight, backLeft, backRight;

    // Mechanism Motors and Servos
    private CRServo leftIntake;
    private DcMotor Shooter;
    private Servo rshServo;
    private DcMotor feedServo;

    // IMU & Odometry State (inches and radians)
    private IMU imu;
    private double robotX = 0.0;
    private double robotY = 0.0;
    private double heading = 0.0;
    private int lastFL = 0, lastFR = 0, lastBL = 0, lastBR = 0;

    // Tunable Constants
    private static final double TICKS_PER_INCH = 45.0;
    private static final double STRAFE_FACTOR = 1.1;
    private static final double DRIVE_KP = 0.04;
    private static final double TURN_KP = 0.6;
    private static final double MAX_AUTO_POWER = 0.55;
    private static final double ARRIVAL_TOLERANCE_IN = 1.5;

    // Intermediate Servo Positions (Adjust these two values to match your TeleOp!)
    private static final double INTERMEDIATE_DOWN_POS = 0.0;
    private static final double INTERMEDIATE_UP_POS = 1.0;

    // =========================================================================
    // FIELD COORDINATES (IN INCHES RELATIVE TO STARTING POSITION = 0, 0)
    // =========================================================================
    private static final double SHOOT_X = 24.0;
    private static final double SHOOT_Y = 24.0;
    private static final double SHOOT_HEADING_DEG = 0.0;

    private static final double INTAKE_START_X = 12.0;
    private static final double INTAKE_START_Y = -18.0;
    private static final double INTAKE_END_X = 36.0;
    private static final double INTAKE_END_Y = -18.0;

    private static final double PARK_X = 0.0;
    private static final double PARK_Y = -36.0;

    @Override
    public void runOpMode() {
        initHardware();

        telemetry.addLine("Auto Initialized - Ready for 2-Tip Cycle (Odometry + IMU Only)");
        telemetry.update();

        waitForStart();

        // Reset encoder baselines and IMU yaw right at start
        if (imu != null) {
            imu.resetYaw();
        }
        lastFL = getEncoderSafe(frontLeft);
        lastFR = getEncoderSafe(frontRight);
        lastBL = getEncoderSafe(backLeft);
        lastBR = getEncoderSafe(backRight);

        if (opModeIsActive()) {
            // -----------------------------------------------------------------
            // STEP 1: Spin up flywheel, drive to firing spot, shoot 4 preloads
            // -----------------------------------------------------------------
            setShooterPower(0.5);
            driveTo(SHOOT_X, SHOOT_Y, SHOOT_HEADING_DEG, 4.0);
            fireVolley(4);

            // -----------------------------------------------------------------
            // STEP 2: Strafe to Garden / floor line & intake 4 staged POLLEN
            // -----------------------------------------------------------------
            setIntakePower(1.0);
            driveTo(INTAKE_START_X, INTAKE_START_Y, 0.0, 4.0);
            driveTo(INTAKE_END_X, INTAKE_END_Y, 0.0, 4.0);
            sleep(300);

            // -----------------------------------------------------------------
            // STEP 3: Return to firing spot & launch 2nd volley
            // -----------------------------------------------------------------
            setShooterPower(0.8);
            driveTo(SHOOT_X, SHOOT_Y, SHOOT_HEADING_DEG, 4.5);
            setIntakePower(0.0);
            fireVolley(4);
            setShooterPower(0.0);

            // -----------------------------------------------------------------
            // STEP 4: Park in LOADING ZONE
            // -----------------------------------------------------------------
            driveTo(PARK_X, PARK_Y, 0.0, 4.0);
        }

        stopAllMotors();
    }

    /**
     * Drives the robot to (targetX, targetY) while maintaining targetHeadingDeg
     * using wheel encoder odometry and IMU heading.
     */
    private void driveTo(double targetX, double targetY, double targetHeadingDeg, double timeoutSec) {
        ElapsedTime timer = new ElapsedTime();
        double targetHeadingRad = Math.toRadians(targetHeadingDeg);

        while (opModeIsActive() && timer.seconds() < timeoutSec) {
            updateOdometry();

            double dx = targetX - robotX;
            double dy = targetY - robotY;
            double distance = Math.hypot(dx, dy);

            // Shortest angular error
            double headingError = normalizeAngle(targetHeadingRad - heading);

            // Check if arrived at position and angle
            if (distance <= ARRIVAL_TOLERANCE_IN && Math.abs(Math.toDegrees(headingError)) < 4.0) {
                break;
            }

            // Convert global X/Y error into robot-relative Forward (ly) and Strafe (lx)
            double cosH = Math.cos(-heading);
            double sinH = Math.sin(-heading);
            double errForward = dx * cosH - dy * sinH;
            double errStrafe = dx * sinH + dy * cosH;

            double ly = clamp(errForward * DRIVE_KP, -MAX_AUTO_POWER, MAX_AUTO_POWER);
            double lx = clamp(errStrafe * DRIVE_KP, -MAX_AUTO_POWER, MAX_AUTO_POWER);
            // Negated headingError so positive yaw error turns counter-clockwise
            double rx = clamp(-headingError * TURN_KP, -0.4, 0.4);

            setMecanumPower(ly, lx, rx);

            telemetry.addData("Target", "(%.1f, %.1f)", targetX, targetY);
            telemetry.addData("Current", "(%.1f, %.1f) H: %.1f", robotX, robotY, Math.toDegrees(heading));
            telemetry.update();
        }

        setMecanumPower(0, 0, 0);
    }

    /**
     * Feeds and launches 'ballCount' pieces using feedServo + rshServo timing.
     */
    private void fireVolley(int ballCount) {
        if (!opModeIsActive()) return;

        // Wait 600ms to ensure flywheel is at full RPM
        sleep(600);

        for (int i = 0; i < ballCount && opModeIsActive(); i++) {
            // Advance ball with feedServo
            if (feedServo != null) {
                feedServo.setPower(1.0);
                sleep(350);
                feedServo.setPower(0.0);
            }

            // Lift intermediate/indexer servo, wait for lift, then lower
            if (rshServo != null) {
                rshServo.setPosition(INTERMEDIATE_UP_POS);
                sleep(400);
                rshServo.setPosition(INTERMEDIATE_DOWN_POS);
            }

            // Brief pause so flywheel recovers speed between shots
            sleep(250);
        }
    }

    // =========================================================================
    // HARDWARE & ODOMETRY HELPERS
    // =========================================================================

    private void initHardware() {
        frontLeft = hardwareMap.tryGet(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.tryGet(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.tryGet(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.tryGet(DcMotorEx.class, "backRight");

        leftIntake = hardwareMap.tryGet(CRServo.class, "leftIntake");
        Shooter = hardwareMap.tryGet(DcMotor.class, "Shooter");
        feedServo = hardwareMap.tryGet(DcMotor.class, "feedServo");
        rshServo = hardwareMap.tryGet(Servo.class, "intermediate");

        // Move intermediate mechanism to its starting resting position
        if (rshServo != null) {
            rshServo.setPosition(INTERMEDIATE_DOWN_POS);
        }

        imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
            );
            imu.initialize(new IMU.Parameters(orientation));
            imu.resetYaw();
        }

        if (frontLeft != null) frontLeft.setDirection(DcMotor.Direction.REVERSE);
        if (backLeft != null) backLeft.setDirection(DcMotor.Direction.REVERSE);
        if (frontRight != null) frontRight.setDirection(DcMotor.Direction.FORWARD);
        if (backRight != null) backRight.setDirection(DcMotor.Direction.FORWARD);

        if (frontLeft != null) frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (frontRight != null) frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (backLeft != null) backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (backRight != null) backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        resetAndEnableEncoder(frontLeft);
        resetAndEnableEncoder(frontRight);
        resetAndEnableEncoder(backLeft);
        resetAndEnableEncoder(backRight);
    }

    private void setMecanumPower(double ly, double lx, double rx) {
        double denominator = Math.max(Math.abs(ly) + Math.abs(lx) + Math.abs(rx), 1.0);
        if (frontLeft != null) frontLeft.setPower((ly + lx + rx) / denominator);
        if (backLeft != null) backLeft.setPower((ly - lx + rx) / denominator);
        if (frontRight != null) frontRight.setPower((ly - lx - rx) / denominator);
        if (backRight != null) backRight.setPower((ly + lx - rx) / denominator);
    }

    private void setShooterPower(double power) {
        if (Shooter != null) Shooter.setPower(power);
    }

    private void setIntakePower(double power) {
        if (leftIntake != null) leftIntake.setPower(power);
    }

    private void stopAllMotors() {
        setMecanumPower(0, 0, 0);
        setShooterPower(0);
        setIntakePower(0);
        if (feedServo != null) feedServo.setPower(0);
    }

    private void updateOdometry() {
        if (imu != null) {
            heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        }
        int curFL = getEncoderSafe(frontLeft);
        int curFR = getEncoderSafe(frontRight);
        int curBL = getEncoderSafe(backLeft);
        int curBR = getEncoderSafe(backRight);

        double dFL = (curFL - lastFL) / TICKS_PER_INCH;
        double dFR = (curFR - lastFR) / TICKS_PER_INCH;
        double dBL = (curBL - lastBL) / TICKS_PER_INCH;
        double dBR = (curBR - lastBR) / TICKS_PER_INCH;

        lastFL = curFL;
        lastFR = curFR;
        lastBL = curBL;
        lastBR = curBR;

        double dForward = (dFL + dFR + dBL + dBR) / 4.0;
        double dStrafe = (dFL - dFR - dBL + dBR) / 4.0 * STRAFE_FACTOR;

        robotX += dForward * Math.cos(heading) - dStrafe * Math.sin(heading);
        robotY += dForward * Math.sin(heading) + dStrafe * Math.cos(heading);
    }

    private void resetAndEnableEncoder(DcMotorEx motor) {
        if (motor != null) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    private int getEncoderSafe(DcMotorEx motor) {
        return (motor != null) ? motor.getCurrentPosition() : 0;
    }

    private double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }

    private double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }
}
