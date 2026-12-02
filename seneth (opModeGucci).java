package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

/**
 * Single-gamepad TeleOp.
 *
 * Drive (arcade style, rear wheels only; front mecanums are passive):
 *   Left stick up/down    = forward / backward
 *   Left stick left/right = turn left / turn rights
 *
 * Shooter: press B to turn ON, press B again to turn OFF.
 *          Hold X to run in reverse.
 *          D-pad RIGHT = speed up, D-pad LEFT = speed down.
 * Intake:  press Y to turn ON, press Y again to turn OFF.
 *          Hold A to run in reverse.
 *          D-pad UP    = speed up, D-pad DOWN = speed down.
 * Feeder:  hold LT to feed forward, RT to feed in reverse.
 */
@TeleOp(name = "Robot TeleOp", group = "Competition")
public class opmodeGucci extends OpMode {

    private DcMotor leftDrive;
    private DcMotor rightDrive;
    private DcMotor shooter;
    private DcMotor intake;
    private CRServo feeder;

    // Tuning
    private static final double DEADZONE   = 0.05;
    private static final double SPEED_STEP = 0.05;  // change per D-pad press
    private static final double MIN_SPEED  = 0.0;
    private static final double MAX_SPEED  = 1.0;

    // Adjustable speeds (power used while the button is held)
    private double shooterSpeed = 0.80;
    private double intakeSpeed  = 0.80;

    // Toggle states: stay on/off until the button is pressed again
    private boolean shooterOn = false;
    private boolean intakeOn  = false;

    // Previous button states for press detection (one action per press)
    private boolean lastDpadUp, lastDpadDown, lastDpadLeft, lastDpadRight;
    private boolean lastB, lastY;

    @Override
    public void init() {
        // Names must match your Robot Configuration on the Driver Hub
        leftDrive  = hardwareMap.get(DcMotor.class, "left_drive");
        rightDrive = hardwareMap.get(DcMotor.class, "right_drive");
        shooter    = hardwareMap.get(DcMotor.class, "shooter");
        intake     = hardwareMap.get(DcMotor.class, "intake");
        feeder     = hardwareMap.get(CRServo.class, "feeder");

        // Flip these if something spins the wrong way
        leftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        feeder.setDirection(DcMotorSimple.Direction.FORWARD);

        leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addData("Status", "Initialized - press START");
        telemetry.update();
    }

    @Override
    public void loop() {
        // ---------- Speed adjustment (one step per D-pad press) ----------
        // Shooter: D-pad horizontal
        if (gamepad1.dpad_right && !lastDpadRight) shooterSpeed += SPEED_STEP;
        if (gamepad1.dpad_left  && !lastDpadLeft)  shooterSpeed -= SPEED_STEP;
        // Intake: D-pad vertical
        if (gamepad1.dpad_up    && !lastDpadUp)    intakeSpeed  += SPEED_STEP;
        if (gamepad1.dpad_down  && !lastDpadDown)  intakeSpeed  -= SPEED_STEP;

        lastDpadUp    = gamepad1.dpad_up;
        lastDpadDown  = gamepad1.dpad_down;
        lastDpadLeft  = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;

        shooterSpeed = Range.clip(shooterSpeed, MIN_SPEED, MAX_SPEED);
        intakeSpeed  = Range.clip(intakeSpeed,  MIN_SPEED, MAX_SPEED);

        // ---------- Arcade drive with the left stick ----------
        // Stick up is negative Y, so invert it. Stick right is positive X.
        double forward = applyDeadzone(-gamepad1.left_stick_y);
        double turn    = applyDeadzone(gamepad1.left_stick_x);

        double leftPower  = forward + turn;
        double rightPower = forward - turn;

        // Scale both down together if either goes past full power
        double max = Math.max(Math.abs(leftPower), Math.abs(rightPower));
        if (max > 1.0) {
            leftPower  /= max;
            rightPower /= max;
        }

        leftDrive.setPower(leftPower);
        rightDrive.setPower(rightPower);

        // ---------- Shooter (B toggles on/off) ----------
        if (gamepad1.b && !lastB) shooterOn = !shooterOn;
        lastB = gamepad1.b;
        double shooterPower = gamepad1.x
                ? -shooterSpeed
                : shooterOn ? shooterSpeed : 0.0;
        shooter.setPower(shooterPower);

        // ---------- Intake (Y toggles on/off) ----------
        if (gamepad1.y && !lastY) intakeOn = !intakeOn;
        lastY = gamepad1.y;
        double intakePower = gamepad1.a
                ? -intakeSpeed
                : intakeOn ? intakeSpeed : 0.0;
        intake.setPower(intakePower);

        // ---------- Feeder (LT forward, RT reverse) ----------
        double feederPower = gamepad1.left_trigger - gamepad1.right_trigger;
        if (Math.abs(feederPower) <= 0.05) feederPower = 0.0;
        feeder.setPower(feederPower);

        // ---------- Telemetry ----------
        telemetry.addLine("=== DRIVE ===");
        telemetry.addData("Stick forward/back", "%.2f", -gamepad1.left_stick_y);
        telemetry.addData("Stick left/right", "%.2f", gamepad1.left_stick_x);
        telemetry.addData("Left motor power", "%.2f", leftDrive.getPower());
        telemetry.addData("Right motor power", "%.2f", rightDrive.getPower());

        telemetry.addLine("=== SHOOTER ===");
        telemetry.addData("State (B/X)", gamepad1.x ? "REVERSE" : shooterOn ? "RUNNING" : "OFF");
        telemetry.addData("Set speed (D-pad R+/L-)", "%.0f%%", shooterSpeed * 100);
        telemetry.addData("Motor power", "%.2f", shooterPower);

        telemetry.addLine("=== INTAKE ===");
        telemetry.addData("State (Y/A)", gamepad1.a ? "REVERSE" : intakeOn ? "RUNNING" : "OFF");
        telemetry.addData("Set speed (D-pad U+/D-)", "%.0f%%", intakeSpeed * 100);
        telemetry.addData("Motor power", "%.2f", intakePower);

        telemetry.addLine("=== FEEDER ===");
        telemetry.addData("State (LT/RT)", feederPower > 0 ? "FORWARD"
                : feederPower < 0 ? "REVERSE" : "OFF");
        telemetry.addData("LT / RT", "%.2f / %.2f",
                gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Servo power", "%.2f", feederPower);

        telemetry.update();
    }

    @Override
    public void stop() {
        leftDrive.setPower(0);
        rightDrive.setPower(0);
        shooter.setPower(0);
        intake.setPower(0);
        feeder.setPower(0);
    }

    private double applyDeadzone(double value) {
        return Math.abs(value) < DEADZONE ? 0.0 : value;
    }
}