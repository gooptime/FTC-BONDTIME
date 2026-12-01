package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Teleop   ", group = "TeleOp")
public class OpMode01 extends LinearOpMode {

    // Drive Motors (Cast as DcMotorEx for enhanced encoder support)
    private DcMotorEx frontLeft;
    private DcMotorEx frontRight;
    private DcMotorEx backLeft;
    private DcMotorEx backRight;

    // Mechanism Motors and Servos
    private CRServo leftIntake;
    private DcMotor Shooter;
    private Servo rshServo;
    private DcMotor feedServo;

    @Override
    public void runOpMode() {
        // Hardware Mapping
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        leftIntake = hardwareMap.get(CRServo.class, "leftIntake");
        Shooter = hardwareMap.get(DcMotor.class, "Shooter");
        feedServo = hardwareMap.get(DcMotor.class, "feedServo");
        rshServo = hardwareMap.get(Servo.class, "intermediate");

        // 1. Motor Directions (Invert Left side so positive power moves robot forward)
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        // 2. Set Zero Power Behavior (Brake)
        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // 3. Encoder Configuration
        frontLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Telemetry Initialization
        telemetry.addLine("Robot Initialized with Encoders");
        telemetry.addLine("Wait for start...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // 4. Mecanum Joystick Control Inputs
            double ly = -gamepad1.left_stick_y;  // Forward/Backward (inverted stick Y)
            double lx = gamepad1.left_stick_x * 1.1; // Strafe Left/Right (1.1 compensates for lateral friction)
            double rx = gamepad1.right_stick_x; // Turn Left/Right

            // 5. Calculate Mecanum Motor Powers
            double denominator = Math.max(Math.abs(ly) + Math.abs(lx) + Math.abs(rx), 1.0);
            double frontLeftPower = (ly + lx + rx) / denominator;
            double backLeftPower = (ly - lx + rx) / denominator;
            double frontRightPower = (ly - lx - rx) / denominator;
            double backRightPower = (ly + lx - rx) / denominator;

            // Apply Powers to Drive Motors
            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);
            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);

            // Mechanism Logic
            boolean a1 = gamepad1.left_bumper;
            boolean Nectar = gamepad1.a;
            boolean Pollen = gamepad1.b;
            boolean open = gamepad1.x;
            double shooter = 0.5 * gamepad1.right_trigger;


            leftIntake.setPower(1);
            Shooter.setPower(shooter);


            if (a1) {
                feedServo.setPower(1);
                sleep(500);
                feedServo.setPower(0);
            }
            if (open) {
                rshServo.setPosition(0.8);
                sleep(300);
                rshServo.setPosition(0.45);
                telemetry.addLine("intermediate");
                telemetry.update();
            }

            // 6. Telemetry Feedback for Encoders
            telemetry.addData("FL Encoder Ticks", frontLeft.getCurrentPosition());
            telemetry.addData("BL Encoder Ticks", backLeft.getCurrentPosition());
            telemetry.addData("FR Encoder Ticks", frontRight.getCurrentPosition());
            telemetry.addData("RB Encoder Ticks", backRight.getCurrentPosition());
            telemetry.update();
        }
    }
}
