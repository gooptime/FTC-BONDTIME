package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

@TeleOp(name = "Teleop2", group = "TeleOp")
public class OpMode02 extends LinearOpMode {

    // Drive Motors
    private DcMotorEx frontLeft;
    private DcMotorEx frontRight;
    private DcMotorEx backLeft;
    private DcMotorEx backRight;

    // Mechanism Motors and Servos
    private CRServo leftIntake;
    private DcMotor Shooter;
    private Servo rshServo;
    private DcMotor feedServo;

    // IMU & Odometry State (in inches and radians)
    private IMU imu;
    private double robotX = 0.0;
    private double robotY = 0.0;
    private double heading = 0.0;

    private int lastFL = 0, lastFR = 0, lastBL = 0, lastBR = 0;

    // Drive Modes & Automated Shooting State Machine
    private boolean fieldCentric = false;
    private boolean lastYPressed = false;
    private boolean lastBPressed = false;

    private enum AutoState {
        IDLE,
        DRIVING_TO_TARGET,
        SPINNING_UP,
        FIRING
    }
    private AutoState autoState = AutoState.IDLE;
    private final ElapsedTime autoTimer = new ElapsedTime();

    // Non-blocking timers for manual mechanisms
    private final ElapsedTime feedTimer = new ElapsedTime();
    private boolean feedRunning = false;
    private final ElapsedTime rshTimer = new ElapsedTime();
    private boolean rshRunning = false;

    // Webcam & AprilTag Vision
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    // Tunable Constants
    private static final double TICKS_PER_INCH = 45.0;
    private static final double STRAFE_FACTOR = 1.1;

    // Target Shooting Pose & AprilTag IDs
    private static final int[] GOAL_TAG_IDS = {30, 31, 32, 33, 34, 35, 36, 37}; // <-- CHANGE THIS to your goal AprilTag IDs
    private double targetX = 24.0;
    private double targetY = 24.0;
    private double targetH = Math.toRadians(0.0); // <-- Aim angle in degrees

    // Control Gains & Tolerances
    private static final double DRIVE_KP = 0.04;
    private static final double TURN_KP = 0.8;
    private static final double MAX_AUTO_POWER = 0.5;
    private static final double ARRIVAL_TOLERANCE_IN = 1.5;
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(3.0);

    @Override
    public void runOpMode() {
        // Hardware Mapping
        frontLeft = hardwareMap.tryGet(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.tryGet(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.tryGet(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.tryGet(DcMotorEx.class, "backRight");

        leftIntake = hardwareMap.tryGet(CRServo.class, "leftIntake");
        Shooter = hardwareMap.tryGet(DcMotor.class, "Shooter");
        feedServo = hardwareMap.tryGet(DcMotor.class, "feedServo");
        rshServo = hardwareMap.tryGet(Servo.class, "intermediate");

        // IMU Setup
        imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            RevHubOrientationOnRobot orientation = new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
            );
            imu.initialize(new IMU.Parameters(orientation));
            imu.resetYaw();
        }

        // Webcam & AprilTag Setup
        initAprilTagWebcam();

        // 1. Motor Directions
        if (frontLeft != null) frontLeft.setDirection(DcMotor.Direction.REVERSE);
        if (backLeft != null) backLeft.setDirection(DcMotor.Direction.REVERSE);
        if (frontRight != null) frontRight.setDirection(DcMotor.Direction.FORWARD);
        if (backRight != null) backRight.setDirection(DcMotor.Direction.FORWARD);

        // 2. Zero Power Behavior
        if (frontLeft != null) frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (frontRight != null) frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (backLeft != null) backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (backRight != null) backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // 3. Encoder Configuration
        resetAndEnableEncoder(frontLeft);
        resetAndEnableEncoder(frontRight);
        resetAndEnableEncoder(backLeft);
        resetAndEnableEncoder(backRight);

        telemetry.addLine("Robot Initialized");
        telemetry.addLine("Webcam status: " + ((aprilTag != null && visionPortal != null) ? "Ready" : "Not detected (odometry fallback)"));
        telemetry.update();

        waitForStart();

        lastFL = getEncoderSafe(frontLeft);
        lastFR = getEncoderSafe(frontRight);
        lastBL = getEncoderSafe(backLeft);
        lastBR = getEncoderSafe(backRight);

        while (opModeIsActive()) {
            // Toggle field-centric vs. robot-centric drive with B
            if (gamepad1.b && !lastBPressed) {
                fieldCentric = !fieldCentric;
            }
            lastBPressed = gamepad1.b;
            if (gamepad1.dpad_down) {
                targetX = robotX;
                targetY = robotY;
                targetH = heading;
            }
            // Reset yaw and estimated coordinates with X
            if (gamepad1.x) {
                if (imu != null) {
                    imu.resetYaw();
                }
                robotX = 0.0;
                robotY = 0.0;
                autoState = AutoState.IDLE;
            }

            // Trigger automated drive-and-shoot sequence when Y is pressed
            if (gamepad1.y && !lastYPressed) {
                autoState = AutoState.DRIVING_TO_TARGET;
            }
            lastYPressed = gamepad1.y;

            // Cancel automated sequence if driver moves joysticks
            if (Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > 0.15
                    || Math.abs(gamepad1.right_stick_x) > 0.15) {
                if (autoState != AutoState.IDLE) {
                    autoState = AutoState.IDLE;
                    if (rshServo != null) rshServo.setPosition(0.5);
                }
            }

            // Update pose from IMU + encoders, then refine with target AprilTag if visible
            updateOdometry();
            updatePoseFromAprilTags();

            // 4. Drive & Shooting State Machine
            double ly = -gamepad1.left_stick_y;
            double lx = gamepad1.left_stick_x * STRAFE_FACTOR;
            double rx = -gamepad1.right_stick_x;

            if (autoState != AutoState.IDLE) {
                // Keep shooter spun up during the entire automated sequence
                if (Shooter != null) Shooter.setPower(0.5);

                switch (autoState) {
                    case DRIVING_TO_TARGET:
                        double dx = targetX - robotX;
                        double dy = targetY - robotY;
                        double distance = Math.hypot(dx, dy);
                        double headingError = AngleUnit.normalizeRadians(targetH - heading);

                        if (distance <= ARRIVAL_TOLERANCE_IN && Math.abs(headingError) <= HEADING_TOLERANCE_RAD) {
                            ly = 0.0;
                            lx = 0.0;
                            rx = 0.0;
                            autoTimer.reset();
                            autoState = AutoState.SPINNING_UP;
                        } else {
                            double cosH = Math.cos(-heading);
                            double sinH = Math.sin(-heading);
                            double errForward = dx * cosH - dy * sinH;
                            double errStrafe = dx * sinH + dy * cosH;

                            ly = clamp(errForward * DRIVE_KP, -MAX_AUTO_POWER, MAX_AUTO_POWER);
                            lx = clamp(errStrafe * DRIVE_KP, -MAX_AUTO_POWER, MAX_AUTO_POWER);
                            rx = clamp(headingError * TURN_KP, -MAX_AUTO_POWER, MAX_AUTO_POWER);
                        }
                        break;

                    case SPINNING_UP:
                        ly = 0.0;
                        lx = 0.0;
                        rx = 0.0;
                        // Wait 1.0 second for shooter wheel to reach full speed
                        if (autoTimer.seconds() >= 1.0) {
                            if (rshServo != null) rshServo.setPosition(0.8);
                            autoTimer.reset();
                            autoState = AutoState.FIRING;
                        }
                        break;

                    case FIRING:
                        ly = 0.0;
                        lx = 0.0;
                        rx = 0.0;
                        // Hold servo open for 1.2 seconds, then reset everything
                        if (autoTimer.seconds() >= 5.0) {
                            if (rshServo != null) rshServo.setPosition(0.5);
                            if (Shooter != null) Shooter.setPower(0.0);
                            autoState = AutoState.IDLE;
                        }
                        break;
                }
            } else {
                // Manual Drive Mode
                if (fieldCentric) {
                    double cosH = Math.cos(-heading);
                    double sinH = Math.sin(-heading);
                    double rotatedForward = ly * cosH - lx * sinH;
                    double rotatedStrafe = ly * sinH + lx * cosH;
                    ly = rotatedForward;
                    lx = rotatedStrafe;
                }

                // Manual Mechanism Controls (only active when not auto-shooting)
                if (Shooter != null) {
                    if (gamepad1.a) {
                        Shooter.setPower(-0.5);
                    } else {
                        Shooter.setPower(0.7 * gamepad1.right_trigger);
                    }
                }

                // Non-blocking feed motor control (Left Bumper = forward, D-Pad Up = reverse)
                if (gamepad1.left_bumper && !feedRunning && feedServo != null) {
                    feedServo.setPower(1.0);
                    feedTimer.reset();
                    feedRunning = true;
                } else if (gamepad1.dpad_up && !feedRunning && feedServo != null) {
                    feedServo.setPower(-1.0);
                    feedTimer.reset();
                    feedRunning = true;
                }
                if (feedRunning && feedTimer.seconds() >= 0.5) {
                    if (feedServo != null) feedServo.setPower(0.0);
                    feedRunning = false;
                }

                // Non-blocking intermediate servo control (Right Bumper)
                if (gamepad1.right_bumper && !rshRunning && rshServo != null) {
                    rshServo.setPosition(0.8);
                    rshTimer.reset();
                    rshRunning = true;
                }
                if (rshRunning && rshTimer.seconds() >= 0.3) {
                    if (rshServo != null) rshServo.setPosition(0.5);
                    rshRunning = false;
                }
            }

            // Intake runs continuously
            if (gamepad1.dpad_left) leftIntake.setPower(1.0);

            // 5. Calculate Mecanum Motor Powers
            double denominator = Math.max(Math.abs(ly) + Math.abs(lx) + Math.abs(rx), 1.0);
            double frontLeftPower = (ly + lx + rx) / denominator;
            double backLeftPower = (ly - lx + rx) / denominator;
            double frontRightPower = (ly - lx - rx) / denominator;
            double backRightPower = (ly + lx - rx) / denominator;

            if (frontLeft != null) frontLeft.setPower(frontLeftPower);
            if (backLeft != null) backLeft.setPower(backLeftPower);
            if (frontRight != null) frontRight.setPower(frontRightPower);
            if (backRight != null) backRight.setPower(backRightPower);

            // 6. Telemetry Feedback
            int detectedGoalTagId = -1;
            if (aprilTag != null && visionPortal != null) {
                for (AprilTagDetection det : aprilTag.getDetections()) {
                    if (det instanceof AprilTagSingleDetection) {
                        AprilTagSingleDetection singleDet = (AprilTagSingleDetection) det;
                        if (isGoalTag(singleDet.id)) {
                            detectedGoalTagId = singleDet.id;
                            break;
                        }
                    }
                }
            }

            telemetry.addData("Drive Status", autoState != AutoState.IDLE ? "AUTO: " + autoState : (fieldCentric ? "Field-Centric" : "Robot-Centric"));
            telemetry.addData("Position (X, Y)", "(%.1f, %.1f) in", robotX, robotY);
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(heading));
            telemetry.addData("Goal Tags " + Arrays.toString(GOAL_TAG_IDS) + " Visible", detectedGoalTagId != -1 ? "Yes (ID: " + detectedGoalTagId + ")" : "No");
            telemetry.update();
        }

        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    private void initAprilTagWebcam() {
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
        if (webcam == null) {
            aprilTag = null;
            visionPortal = null;
            return;
        }

        Position cameraPosition = new Position(
                DistanceUnit.INCH,
                0.0,
                6.0,
                10.0,
                0
        );

        YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(
                AngleUnit.DEGREES,
                0.0,
                0.0,
                0.0,
                0
        );

        aprilTag = new AprilTagProcessor.Builder()
                .setCameraPose(cameraPosition, cameraOrientation)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(webcam)
                .addProcessor(aprilTag)
                .build();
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

        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);
        robotX += dForward * cosH - dStrafe * sinH;
        robotY += dForward * sinH + dStrafe * cosH;
    }

    private void updatePoseFromAprilTags() {
        if (aprilTag == null || visionPortal == null) {
            return;
        }

        List<AprilTagDetection> detections = aprilTag.getDetections();
        if (detections == null || detections.isEmpty()) {
            return;
        }

        // Only update pose when any of the specified goal AprilTags are detected
        for (AprilTagDetection det : detections) {
            if (det instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection singleDet = (AprilTagSingleDetection) det;
                if (isGoalTag(singleDet.id) && det.ftcPose != null) {
                    double rangeIn = det.ftcPose.range;
                    double bearingRad = Math.toRadians(-det.ftcPose.bearing);

                    heading = Math.toRadians(-det.ftcPose.yaw);
                    robotX = rangeIn * Math.cos(heading + bearingRad);
                    robotY = rangeIn * Math.sin(heading + bearingRad);
                    break;
                }
            }
        }
    }

    private boolean isGoalTag(int id) {
        for (int goalId : GOAL_TAG_IDS) {
            if (id == goalId) {
                return true;
            }
        }
        return false;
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
}
