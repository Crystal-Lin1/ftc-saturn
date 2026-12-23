package tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Drive Turret Intake Test", group = "Test")
public class DriveTurretIntakeTest extends LinearOpMode {

    private static final double TARGET_RPM = 5200.0;
    private static final double TICKS_PER_REV = 28.0;
    private static final double TARGET_TICKS_PER_SEC = TARGET_RPM / 60.0 * TICKS_PER_REV;

    private static final double P = 10.0;
    private static final double I = 0.0;
    private static final double D = 0.0;
    private static final double F = 13.5;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "Fl");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "Fr");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "Bl");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "Br");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotorEx leftShooter = hardwareMap.get(DcMotorEx.class, "left_shooter");
        DcMotorEx rightShooter = hardwareMap.get(DcMotorEx.class, "right_shooter");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        leftShooter.setDirection(DcMotorSimple.Direction.FORWARD);
        rightShooter.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor motor : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rightShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        leftShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftShooter.setVelocityPIDFCoefficients(P, I, D, F);
        rightShooter.setVelocityPIDFCoefficients(P, I, D, F);

        telemetry.addLine("Left stick=drive/strafe; right stick=turn");
        telemetry.addLine("Right trigger=turret; A=intake; B=reverse intake");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double forward = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            double frontLeftPower = forward + strafe + turn;
            double frontRightPower = forward - strafe - turn;
            double backLeftPower = forward - strafe + turn;
            double backRightPower = forward + strafe - turn;

            double maxPower = Math.max(1.0,
                    Math.max(Math.abs(frontLeftPower),
                    Math.max(Math.abs(frontRightPower),
                    Math.max(Math.abs(backLeftPower), Math.abs(backRightPower)))));

            frontLeft.setPower(frontLeftPower / maxPower);
            frontRight.setPower(frontRightPower / maxPower);
            backLeft.setPower(backLeftPower / maxPower);
            backRight.setPower(backRightPower / maxPower);

            if (gamepad1.right_trigger > 0.1) {
                leftShooter.setVelocity(TARGET_TICKS_PER_SEC);
                rightShooter.setVelocity(TARGET_TICKS_PER_SEC);
            } else {
                leftShooter.setVelocity(0.0);
                rightShooter.setVelocity(0.0);
            }

            double intakePower = gamepad1.a ? 1.0 : gamepad1.b ? -1.0 : 0.0;
            intake.setPower(intakePower);

            double leftActualRpm = leftShooter.getVelocity() / TICKS_PER_REV * 60.0;
            double rightActualRpm = rightShooter.getVelocity() / TICKS_PER_REV * 60.0;
            telemetry.addData("Drive FL / FR", "%.2f / %.2f",
                    frontLeftPower / maxPower, frontRightPower / maxPower);
            telemetry.addData("Drive BL / BR", "%.2f / %.2f",
                    backLeftPower / maxPower, backRightPower / maxPower);
            telemetry.addData("Left / Right Turret RPM", "%.0f / %.0f",
                    leftActualRpm, rightActualRpm);
            telemetry.addData("Intake Power", "%.1f", intakePower);
            telemetry.update();
        }

        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
        intake.setPower(0.0);
        leftShooter.setVelocity(0.0);
        rightShooter.setVelocity(0.0);
        leftShooter.setPower(0.0);
        rightShooter.setPower(0.0);
    }
}
