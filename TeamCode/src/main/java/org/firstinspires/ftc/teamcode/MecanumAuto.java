package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Config
@Autonomous(name = "Hive Shot Auto", preselectTeleOp = "MecanumTeleOp")
public class MecanumAuto extends LinearOpMode {

    public static double START_X_IN = 47.1341;
    public static double START_Y_IN = 8.9263;
    public static double START_HEADING_DEG = 90.0;
    public static double TARGET_X_IN = 5.619;
    public static double TARGET_Y_IN = 98.0896;
    public static double TARGET_HEADING_DEG = -65.033;

    public static double MAX_DRIVE_POWER = 0.4;
    public static double MIN_DRIVE_POWER = 0.12;
    public static double DRIVE_KP = 0.025;
    public static double POSITION_TOLERANCE_IN = 1.0;
    public static double HEADING_KP = 0.8;
    public static double MAX_TURN_POWER = 0.3;
    public static double HEADING_TOLERANCE_DEG = 2.0;
    public static double PATH_TIMEOUT_S = 10.0;

    public static double SHOOTER_RPM = 3000.0;
    public static double RPM_READY_TOLERANCE = 50.0;
    public static double SPINUP_TIMEOUT_S = 4.0;
    public static double PUSHER_HOME_POSITION = 0.0;
    public static double PUSHER_EXTENDED_POSITION = 0.5;
    public static double GATE_CLOSED_POSITION = 0.0;
    public static double GATE_OPEN_POSITION = 0.5;
    public static double PUSHER_RATE_PER_SECOND = 0.25;

    private static final String FLYWHEEL = "flywheel";
    private static final String GATE = "gate";
    private static final String PUSHER = "pusher";
    private static final double TICKS_PER_REV = 28.0;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, MecanumTeleOp.FL);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, MecanumTeleOp.FR);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, MecanumTeleOp.BL);
        DcMotor backRight = hardwareMap.get(DcMotor.class, MecanumTeleOp.BR);
        DcMotor[] motors = {frontLeft, frontRight, backLeft, backRight};
        for (DcMotor motor : motors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0.0);

        Servo gate = hardwareMap.get(Servo.class, GATE);
        Servo pusher = hardwareMap.get(Servo.class, PUSHER);
        gate.setPosition(GATE_CLOSED_POSITION);
        pusher.setPosition(PUSHER_HOME_POSITION);

        GoBildaPinpointDriver pinpoint = MecanumTeleOp.initPinpoint(hardwareMap);
        pinpoint.resetPosAndIMU();
        sleep(400);
        RobotState.poseValid = false;

        boolean blue = RobotState.blueAlliance;
        while (opModeInInit()) {
            if (gamepad1.x) blue = true;
            if (gamepad1.b) blue = false;
            telemetry.addLine("Hive Shot Auto - gamepad1 X=BLUE, B=RED");
            telemetry.addData("Alliance", blue ? "BLUE" : "RED");
            telemetry.addData("Start (in, deg)", "%.2f, %.2f, %.2f",
                    START_X_IN, START_Y_IN, START_HEADING_DEG);
            telemetry.addData("Target (in, deg)", "%.2f, %.2f, %.3f",
                    TARGET_X_IN, TARGET_Y_IN, TARGET_HEADING_DEG);
            telemetry.update();
        }
        if (isStopRequested()) return;

        RobotState.blueAlliance = blue;
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, START_X_IN, START_Y_IN,
                AngleUnit.DEGREES, START_HEADING_DEG));
        pinpoint.update();
        RobotState.poseValid = true;

        boolean reachedTarget = driveToTarget(pinpoint, motors);
        if (reachedTarget && opModeIsActive()) {
            shootOne(flywheel, gate, pusher);
        } else {
            telemetry.addLine("Path did not reach target; skipping shot.");
            telemetry.update();
        }

        stopMotors(motors);
        flywheel.setVelocity(0.0);
        flywheel.setPower(0.0);
        gate.setPosition(GATE_CLOSED_POSITION);
        pusher.setPosition(PUSHER_HOME_POSITION);
        while (opModeIsActive()) idle();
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
            double headingError = HiveAim.headingError(targetHeading, heading);

            if (distance <= POSITION_TOLERANCE_IN && Math.abs(headingError) <= headingTolerance) {
                stopMotors(motors);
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

            telemetry.addData("Path time", "%.1f / %.1f s", timer.seconds(), PATH_TIMEOUT_S);
            telemetry.addData("Pose", "%.1f, %.1f, %.1f deg",
                    x, y, Math.toDegrees(heading));
            telemetry.addData("Remaining", "%.1f in", distance);
            telemetry.addData("Heading error", "%.1f deg", Math.toDegrees(headingError));
            telemetry.update();
            idle();
        }

        stopMotors(motors);
        return false;
    }

    private void shootOne(DcMotorEx flywheel, Servo gate, Servo pusher) {
        flywheel.setVelocity(SHOOTER_RPM * TICKS_PER_REV / 60.0);
        ElapsedTime timer = new ElapsedTime();
        boolean atSpeed = false;

        while (opModeIsActive() && timer.seconds() < SPINUP_TIMEOUT_S) {
            double currentRPM = flywheel.getVelocity() * 60.0 / TICKS_PER_REV;
            telemetry.addData("Shooter RPM", "%.0f / %.0f", currentRPM, SHOOTER_RPM);
            telemetry.addLine("Spinning up");
            telemetry.update();
            if (Math.abs(currentRPM - SHOOTER_RPM) <= RPM_READY_TOLERANCE) {
                atSpeed = true;
                break;
            }
            idle();
        }

        if (!atSpeed || !opModeIsActive()) {
            telemetry.addLine("Flywheel did not reach target RPM; skipping shot.");
            telemetry.update();
            return;
        }

        gate.setPosition(GATE_OPEN_POSITION);
        sleep(200);
        double pusherPosition = movePusher(pusher, PUSHER_HOME_POSITION,
                PUSHER_EXTENDED_POSITION);
        movePusher(pusher, pusherPosition, PUSHER_HOME_POSITION);
        gate.setPosition(GATE_CLOSED_POSITION);
    }

    private double movePusher(Servo pusher, double position, double target) {
        long previousNanos = System.nanoTime();
        while (opModeIsActive() && Math.abs(target - position) > 0.001) {
            long now = System.nanoTime();
            double dt = Math.min((now - previousNanos) / 1_000_000_000.0, 0.1);
            previousNanos = now;
            double step = PUSHER_RATE_PER_SECOND * dt;
            if (target > position) {
                position = Math.min(target, position + step);
            } else {
                position = Math.max(target, position - step);
            }
            pusher.setPosition(position);
            telemetry.addData("Pusher position", "%.2f / %.2f", position, target);
            telemetry.update();
            sleep(20);
        }
        return position;
    }

    private static void setDrivePowers(DcMotor[] motors, double drive, double strafe, double turn) {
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
