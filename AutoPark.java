org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Auto Drive Forward 2s", group = "Autonomous")
public class AutoPark extends LinearOpMode {

    private DcMotorEx frontLeft;
    private DcMotorEx frontRight;
    private DcMotorEx backLeft;
    private DcMotorEx backRight;

    private final ElapsedTime runtime = new ElapsedTime();

    // Adjust speed between 0.0 and 1.0 as needed
    private static final double DRIVE_POWER = 0.5;
    private static final double DRIVE_TIME_SECONDS = 2.0;

    @Override
    public void runOpMode() {
        // 1. Hardware Mapping (matches your TeleOp names)
        frontLeft = hardwareMap.tryGet(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.tryGet(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.tryGet(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.tryGet(DcMotorEx.class, "backRight");

        // 2. Motor Directions (matches your TeleOp directions)
        if (frontLeft != null) frontLeft.setDirection(DcMotor.Direction.REVERSE);
        if (backLeft != null) backLeft.setDirection(DcMotor.Direction.REVERSE);
        if (frontRight != null) frontRight.setDirection(DcMotor.Direction.FORWARD);
        if (backRight != null) backRight.setDirection(DcMotor.Direction.FORWARD);

        // 3. Zero Power Behavior (BRAKE stops the robot immediately when power hits 0)
        if (frontLeft != null) frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (frontRight != null) frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (backLeft != null) backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (backRight != null) backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Autonomous Ready");
        telemetry.update();

        // Wait for the driver to press PLAY
        waitForStart();

        // Reset the timer right when PLAY is pressed
        runtime.reset();

        // 4. Drive forward for 2.0 seconds
        while (opModeIsActive() && runtime.seconds() < DRIVE_TIME_SECONDS) {
            setDrivePower(DRIVE_POWER);

            telemetry.addData("Status", "Driving Forward");
            telemetry.addData("Time", "%.1f / %.1f sec", runtime.seconds(), DRIVE_TIME_SECONDS);
            telemetry.update();
        }

        // 5. Stop all motors
        setDrivePower(0.0);

        telemetry.addData("Status", "Complete");
        telemetry.update();
    }

    private void setDrivePower(double power) {
        if (frontLeft != null) frontLeft.setPower(power);
        if (frontRight != null) frontRight.setPower(power);
        if (backLeft != null) backLeft.setPower(power);
        if (backRight != null) backRight.setPower(power);
    }
}{
}
