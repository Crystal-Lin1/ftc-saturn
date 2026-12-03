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

/**
 * Leave autonomous: drives straight off the starting position using Pinpoint odometry, then stops.
 * The pose it ends with is handed to TeleOp so auto-aim keeps working without a re-zero.
 */
@Config
@Autonomous(name = "Leave Auto", preselectTeleOp = "MecanumTeleOp")
public class MecanumAuto extends LinearOpMode {

    // Distance to drive in inches. Negative drives backward.
    public static double LEAVE_DISTANCE_IN = 24.0;
    public static double DRIVE_POWER = 0.4;
    public static double MIN_POWER = 0.15;
    // Power per inch remaining, so the robot slows down as it arrives.
    public static double SLOWDOWN_KP = 0.08;
    public static double HEADING_KP = 1.0;
    public static double STOP_TOLERANCE_IN = 0.5;
    // Safety: stop after this long even if odometry never reports the distance.
    public static double TIMEOUT_S = 4.0;
    // Wait before moving, to stay out of an alliance partner's way.
    public static double START_DELAY_S = 0.0;

    /** Forward power for the distance still to go (signed, inches). */
    static double leavePower(double remainingIn) {
        if (Math.abs(remainingIn) <= STOP_TOLERANCE_IN) return 0.0;
        double p = Math.abs(remainingIn) * SLOWDOWN_KP;
        p = Math.max(MIN_POWER, Math.min(Math.abs(DRIVE_POWER), p));
        return Math.signum(remainingIn) * p;
    }

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, MecanumTeleOp.FL);
        DcMotor frontRight = hardwareMap.get(DcMotor.class, MecanumTeleOp.FR);
        DcMotor backLeft = hardwareMap.get(DcMotor.class, MecanumTeleOp.BL);
        DcMotor backRight = hardwareMap.get(DcMotor.class, MecanumTeleOp.BR);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);
        DcMotor[] motors = {frontLeft, frontRight, backLeft, backRight};
        for (DcMotor m : motors) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Robot must be still here: this recalibrates the Pinpoint IMU.
        GoBildaPinpointDriver pinpoint = MecanumTeleOp.initPinpoint(hardwareMap);
        pinpoint.resetPosAndIMU();
        sleep(400);
        RobotState.poseValid = false;

        boolean blue = RobotState.blueAlliance;
        while (opModeInInit()) {
            if (gamepad1.x) blue = true;
            if (gamepad1.b) blue = false;
            telemetry.addLine("Leave Auto - gamepad1 X = BLUE, B = RED");
            telemetry.addData("Alliance", blue ? "BLUE" : "RED");
            telemetry.addData("Will drive (in)", "%.1f", LEAVE_DISTANCE_IN);
            telemetry.update();
        }
        if (isStopRequested()) return;

        RobotState.blueAlliance = blue;
        pinpoint.setPosition(MecanumTeleOp.startPose(blue));
        sleep(50);
        pinpoint.update();
        Pose2D start = pinpoint.getPosition();
        double startX = start.getX(DistanceUnit.INCH);
        double startY = start.getY(DistanceUnit.INCH);
        double startHeading = start.getHeading(AngleUnit.RADIANS);
        // From here on the Pinpoint holds a real field pose, even if we are stopped early.
        RobotState.poseValid = true;

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < START_DELAY_S) {
            telemetry.addData("Waiting (s)", "%.1f", START_DELAY_S - timer.seconds());
            telemetry.update();
        }

        timer.reset();
        while (opModeIsActive() && timer.seconds() < TIMEOUT_S) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double dx = pose.getX(DistanceUnit.INCH) - startX;
            double dy = pose.getY(DistanceUnit.INCH) - startY;
            // Distance travelled along the direction the robot was facing at the start.
            double travelled = dx * Math.cos(startHeading) + dy * Math.sin(startHeading);
            double drive = leavePower(LEAVE_DISTANCE_IN - travelled);
            if (drive == 0.0) break;

            // Hold the starting heading. Positive turn = clockwise, heading is CCW positive.
            double headingError = HiveAim.headingError(startHeading,
                    pose.getHeading(AngleUnit.RADIANS));
            double turn = Math.max(-0.3, Math.min(0.3, -HEADING_KP * headingError));

            frontLeft.setPower(drive + turn);
            frontRight.setPower(drive - turn);
            backLeft.setPower(drive + turn);
            backRight.setPower(drive - turn);

            telemetry.addData("Travelled (in)", "%.1f / %.1f", travelled, LEAVE_DISTANCE_IN);
            telemetry.update();
        }
        for (DcMotor m : motors) m.setPower(0);

        telemetry.addLine("Leave Auto done");
        telemetry.update();
        while (opModeIsActive()) idle();
    }
}
