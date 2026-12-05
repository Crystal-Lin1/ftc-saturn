package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Config
@Autonomous(name = "Blue Mecanum Path Auto", preselectTeleOp = "MecanumTeleOp")
public class BlueMecanumAuto extends LinearOpMode {

    public static double START_X_IN = 96.4921;
    public static double START_Y_IN = 128.8866;
    public static double START_HEADING_DEG = 90.0;
    public static double TARGET_X_IN = 135.2996;
    public static double TARGET_Y_IN = 37.3515;
    public static double TARGET_HEADING_DEG = 112.9751;

    public static double MAX_DRIVE_POWER = 0.4;
    public static double MIN_DRIVE_POWER = 0.12;
    public static double DRIVE_KP = 0.025;
    public static double POSITION_TOLERANCE_IN = 1.0;
    public static double HEADING_KP = 0.8;
    public static double MAX_TURN_POWER = 0.3;
    public static double HEADING_TOLERANCE_DEG = 2.0;
    public static double PATH_TIMEOUT_S = 10.0;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, MecanumTeleOp.FL);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, MecanumTeleOp.FR);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, MecanumTeleOp.BL);
        DcMotor backRight = hardwareMap.get(DcMotor.class, MecanumTeleOp.BR);
        DcMotor[] motors = {frontLeft, frontRight, backLeft, backRight};

        for (DcMotor motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setPower(0.0);
        }
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        GoBildaPinpointDriver pinpoint = MecanumTeleOp.initPinpoint(hardwareMap);
        pinpoint.resetPosAndIMU();
        sleep(400);
        RobotState.poseValid = false;

        telemetry.addLine("Blue point-to-point auto");
        telemetry.addData("Start", "%.2f, %.2f, %.2f deg",
                START_X_IN, START_Y_IN, START_HEADING_DEG);
        telemetry.addData("Target", "%.2f, %.2f, %.2f deg",
                TARGET_X_IN, TARGET_Y_IN, TARGET_HEADING_DEG);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        RobotState.blueAlliance = true;
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, START_X_IN, START_Y_IN,
                AngleUnit.DEGREES, START_HEADING_DEG));
        pinpoint.update();
        RobotState.poseValid = true;

        boolean reachedTarget = driveToTarget(pinpoint, motors);
        stopMotors(motors);

        telemetry.addLine(reachedTarget ? "Target reached." : "Path timed out.");
        telemetry.update();
    }

    private boolean driveToTarget(GoBildaPinpointDriver pinpoint, DcMotor[] motors) {
        ElapsedTime timer = new ElapsedTime();
        double targetHeading = Math.toRadians(TARGET_HEADING_DEG);
        double headingTolerance = Math.toRadians(HEADING_TOLERANCE_DEG);

        while (opModeIsActive() && timer.seconds() < PATH_TIMEOUT_S) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double x = pose.getX(DistanceUnit.INCH);
            double y = pose.getY(DistanceUnit.INCH);
            double heading = pose.getHeading(AngleUnit.RADIANS);
            double errorX = TARGET_X_IN - x;
            double errorY = TARGET_Y_IN - y;
            double distance = Math.hypot(errorX, errorY);
            double headingError = angleError(targetHeading, heading);

            if (distance <= POSITION_TOLERANCE_IN
                    && Math.abs(headingError) <= headingTolerance) {
                return true;
            }

            double fieldX = 0.0;
            double fieldY = 0.0;
            if (distance > POSITION_TOLERANCE_IN) {
                double translationPower = Math.min(MAX_DRIVE_POWER, distance * DRIVE_KP);
                translationPower = Math.max(MIN_DRIVE_POWER, translationPower);
                fieldX = translationPower * errorX / distance;
                fieldY = translationPower * errorY / distance;
            }

            double forward = fieldX * Math.cos(heading) + fieldY * Math.sin(heading);
            double strafe = -fieldX * Math.sin(heading) + fieldY * Math.cos(heading);
            double turn = clamp(-HEADING_KP * headingError, -MAX_TURN_POWER, MAX_TURN_POWER);
            setDrivePowers(motors, forward, strafe, turn);

            telemetry.addData("Auto time", "%.1f / %.1f s", timer.seconds(), PATH_TIMEOUT_S);
            telemetry.addData("Pose", "%.1f, %.1f, %.1f deg",
                    x, y, Math.toDegrees(heading));
            telemetry.addData("Remaining", "%.1f in", distance);
            telemetry.addData("Heading error", "%.1f deg", Math.toDegrees(headingError));
            telemetry.update();
            idle();
        }

        return false;
    }

    private static double angleError(double target, double current) {
        double error = target - current;
        while (error > Math.PI) error -= 2.0 * Math.PI;
        while (error < -Math.PI) error += 2.0 * Math.PI;
        return error;
    }

    private static void setDrivePowers(DcMotor[] motors,
                                       double drive, double strafe, double turn) {
        double fl = drive + strafe + turn;
        double fr = drive - strafe - turn;
        double bl = drive - strafe + turn;
        double br = drive + strafe - turn;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        motors[0].setPower(fl / max);
        motors[1].setPower(fr / max);
        motors[2].setPower(bl / max);
        motors[3].setPower(br / max);
    }

    private static void stopMotors(DcMotor[] motors) {
        for (DcMotor motor : motors) motor.setPower(0.0);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
