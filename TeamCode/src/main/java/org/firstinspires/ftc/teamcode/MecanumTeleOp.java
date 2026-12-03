package org.firstinspires.ftc.teamcode;

import android.graphics.Color;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;

@Config
@TeleOp(name = "MecanumTeleOp")
public class MecanumTeleOp extends LinearOpMode {

    // ---- Verify these against Configure Robot ----
    static final String FL = "Fl";
    static final String FR = "Fr";
    static final String BL = "Bl";
    static final String BR = "Br";
    private static final String INTAKE = "intake";
    private static final String FLYWHEEL = "flywheel";
    private static final String COLOR = "color_sensor";

    private static final String PINPOINT = "pinpoint";

    private static final double TICKS_PER_REV = 28.0;

    // ===== AUTO-AIM SETTINGS =====
    // Everything below is public static + @Config so it can be changed live from FTC Dashboard.
    // Field coordinates are inches, origin at field center, heading 0 = facing +X,
    // counter-clockwise positive (standard FTC field coordinate system).

    // TODO: PLACEHOLDERS - measure the real hive positions on the field.
    public static double BLUE_HIVE_X = -60.0, BLUE_HIVE_Y = 60.0;
    public static double RED_HIVE_X = -60.0, RED_HIVE_Y = -60.0;

    // TODO: where the robot is placed when TeleOp is initialized (per alliance).
    public static double BLUE_START_X = 0.0, BLUE_START_Y = 0.0, BLUE_START_HEADING_DEG = 0.0;
    public static double RED_START_X = 0.0, RED_START_Y = 0.0, RED_START_HEADING_DEG = 0.0;

    // TODO: measure on the robot (mm). X pod offset: how far LEFT (+) of the tracking point the
    // forward pod is. Y pod offset: how far FORWARD (+) of the tracking point the strafe pod is.
    public static double X_POD_OFFSET_MM = -84.0;
    public static double Y_POD_OFFSET_MM = -168.0;
    // Flip if X does not increase driving forward / Y does not increase strafing left.
    public static boolean X_POD_REVERSED = false;
    public static boolean Y_POD_REVERSED = false;

    // Angle of the shooter relative to the robot's front (0 = shoots forward, 180 = out the back).
    public static double SHOOTER_OFFSET_DEG = 0.0;

    // Heading controller: turn power = kP * error(rad) + kD * d(error)/dt, plus kS to beat friction.
    public static double AIM_KP = 1.2;
    public static double AIM_KD = 0.08;
    public static double AIM_KS = 0.05;
    public static double AIM_MAX_TURN = 0.8;
    public static double AIM_TOLERANCE_DEG = 1.5;

    // ===== AUTO FLYWHEEL RPM =====
    // TODO: fill in from testing. Each row is {distance to hive in inches, RPM that scored}.
    // Record rows with gamepad2 Y after a shot scores (they are saved to SHOT_LOG_PATH and shown
    // in telemetry), then copy them here so they survive a restart. Needs 2+ different distances.
    public static final double[][] SHOT_DATA = {
    };
    public static final String SHOT_LOG_PATH = "/sdcard/FIRST/hive_shots.csv";
    // Flywheel counts as "at speed" within this many RPM of the target.
    public static double RPM_READY_TOLERANCE = 50.0;

    private DcMotor frontLeft, frontRight, backLeft, backRight, intake;
    private DcMotorEx flywheel;
    private NormalizedColorSensor sensor;
    private GoBildaPinpointDriver pinpoint;

    private boolean blueAlliance = true;

    private double targetRPM = 3000.0;
    private boolean flywheelOn = false;

    private boolean autoRPM = false;
    private double rpmTrim = 0.0;
    private final List<double[]> sessionShots = new ArrayList<>();
    private FlywheelRegression rpmModel = new FlywheelRegression(SHOT_DATA);

    @Override
    public void runOpMode() {
        // Drive
        frontLeft = hardwareMap.get(DcMotor.class, FL);
        frontRight = hardwareMap.get(DcMotor.class, FR);
        backLeft = hardwareMap.get(DcMotor.class, BL);
        backRight = hardwareMap.get(DcMotor.class, BR);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        backRight.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Intake
        intake = hardwareMap.get(DcMotor.class, INTAKE);

        // Flywheel
        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Color sensor
        sensor = hardwareMap.get(NormalizedColorSensor.class, COLOR);
        sensor.setGain(2);
        if (sensor instanceof SwitchableLight) {
            ((SwitchableLight) sensor).enableLight(true);
        }

        // Pinpoint odometry computer + two pods
        pinpoint = initPinpoint(hardwareMap);
        // Keep the pose an autonomous left behind; otherwise start from the start pose.
        boolean keepPose = RobotState.poseValid;
        blueAlliance = RobotState.blueAlliance;
        if (!keepPose) {
            // Robot must be still: this recalibrates the IMU (~0.25 s).
            pinpoint.resetPosAndIMU();
            sleep(400);
        }

        boolean lastUp = false, lastDown = false, lastX2 = false, lastY2 = false;
        boolean lastInitY = false;
        HiveAim aim = new HiveAim();

        // Alliance select while waiting for start
        while (opModeInInit()) {
            if (gamepad1.x) blueAlliance = true;
            if (gamepad1.b) blueAlliance = false;
            // Y discards the pose from auto and re-zeros at the start pose (robot must be still).
            if (gamepad1.y && !lastInitY) {
                keepPose = false;
                pinpoint.resetPosAndIMU();
            }
            lastInitY = gamepad1.y;
            telemetry.addLine("Ready - gamepad1 X = BLUE, B = RED");
            telemetry.addData("Alliance", blueAlliance ? "BLUE" : "RED");
            telemetry.addData("Pose", keepPose ? "kept from auto (Y = reset to start pose)"
                    : "will start at the start pose");
            telemetry.update();
        }
        if (isStopRequested()) return;
        RobotState.blueAlliance = blueAlliance;
        if (!keepPose) setStartPose();
        RobotState.poseValid = true;

        while (opModeIsActive()) {
            // ===== DRIVE (gamepad1 sticks) =====
            double drive = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            // ===== AUTO-AIM (hold gamepad1 left bumper) =====
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double x = pose.getX(DistanceUnit.INCH);
            double y = pose.getY(DistanceUnit.INCH);
            double heading = pose.getHeading(AngleUnit.RADIANS);

            // Robot placed back on its start spot: gamepad1 Y re-syncs odometry to the start pose.
            if (gamepad1.y) setStartPose();

            double hiveX = blueAlliance ? BLUE_HIVE_X : RED_HIVE_X;
            double hiveY = blueAlliance ? BLUE_HIVE_Y : RED_HIVE_Y;
            double targetHeading = HiveAim.targetHeading(x, y, hiveX, hiveY,
                    Math.toRadians(SHOOTER_OFFSET_DEG));
            double aimError = HiveAim.headingError(targetHeading, heading);
            double tolerance = Math.toRadians(AIM_TOLERANCE_DEG);
            boolean onTarget = Math.abs(aimError) <= tolerance;

            boolean aiming = gamepad1.left_bumper;
            if (aiming) {
                turn = aim.update(aimError, System.nanoTime(),
                        AIM_KP, AIM_KD, AIM_KS, AIM_MAX_TURN, tolerance);
            } else {
                aim.reset();
            }

            double fl = drive + strafe + turn;
            double fr = drive - strafe - turn;
            double bl = drive - strafe + turn;
            double br = drive + strafe - turn;

            double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                    Math.max(Math.abs(bl), Math.abs(br)));
            if (max > 1.0) { fl /= max; fr /= max; bl /= max; br /= max; }

            frontLeft.setPower(fl);
            frontRight.setPower(fr);
            backLeft.setPower(bl);
            backRight.setPower(br);

            // ===== FLYWHEEL (gamepad2) =====
            double hiveDistance = Math.hypot(hiveX - x, hiveY - y);

            // X toggles auto RPM (from the distance regression) once there is enough shot data.
            if (gamepad2.x && !lastX2) autoRPM = !autoRPM && rpmModel.isValid();
            lastX2 = gamepad2.x;

            // D-pad: in manual it sets the RPM, in auto it trims the regression's answer.
            double step = (gamepad2.dpad_up && !lastUp ? 100.0 : 0.0)
                    - (gamepad2.dpad_down && !lastDown ? 100.0 : 0.0);
            lastUp = gamepad2.dpad_up;
            lastDown = gamepad2.dpad_down;
            if (autoRPM) {
                rpmTrim += step;
                targetRPM = Math.max(0.0, rpmModel.rpmFor(hiveDistance) + rpmTrim);
            } else {
                targetRPM = Math.max(0.0, targetRPM + step);
            }

            // Y records "this RPM scored from this distance" for the regression.
            if (gamepad2.y && !lastY2) recordShot(hiveDistance, targetRPM);
            lastY2 = gamepad2.y;

            if (gamepad2.a) flywheelOn = true;
            if (gamepad2.b) flywheelOn = false;

            if (flywheelOn) {
                flywheel.setVelocity(targetRPM * TICKS_PER_REV / 60.0);
            } else {
                flywheel.setPower(0);
            }
            double currentRPM = flywheel.getVelocity() * 60.0 / TICKS_PER_REV;

            // ===== COLOR SENSOR AND AUTOMATIC INTAKE =====
            NormalizedRGBA c = sensor.getNormalizedColors();
            float maxC = Math.max(c.red, Math.max(c.green, c.blue));
            float[] hsv = new float[3];
            if (maxC > 0) {
                Color.RGBToHSV((int) (255 * c.red / maxC),
                        (int) (255 * c.green / maxC),
                        (int) (255 * c.blue / maxC), hsv);
            }
            double dist = (sensor instanceof DistanceSensor)
                    ? ((DistanceSensor) sensor).getDistance(DistanceUnit.CM) : -1;

            String detected = classify(hsv[0], hsv[1], dist);
            boolean ballDetected = detected.equals("Blue Nectar")
                    || detected.equals("Red Nectar")
                    || detected.equals("Yellow Pollen");
            // gamepad2 triggers override the automatic intake: right = feed in, left = spit out.
            double intakePower = ballDetected ? 0.8 : 0;
            if (gamepad2.right_trigger > 0.1) intakePower = 0.8 * gamepad2.right_trigger;
            if (gamepad2.left_trigger > 0.1) intakePower = -0.8 * gamepad2.left_trigger;
            intake.setPower(intakePower);

            boolean atSpeed = flywheelOn && Math.abs(currentRPM - targetRPM) <= RPM_READY_TOLERANCE;

            telemetry.addData("Alliance", blueAlliance ? "BLUE" : "RED");
            telemetry.addData("Pose (in, deg)", "%.1f, %.1f, %.1f", x, y, Math.toDegrees(heading));
            telemetry.addData("Auto-aim", aiming ? (onTarget ? "LOCKED" : "TURNING") : "off");
            telemetry.addData("Aim error (deg)", "%.1f", Math.toDegrees(aimError));
            telemetry.addData("Hive distance (in)", "%.1f", hiveDistance);
            telemetry.addData("READY TO SHOOT", (atSpeed && onTarget) ? "YES" : "no");
            telemetry.addData("Detected", detected);
            telemetry.addData("Intake", "%.2f", intakePower);
            telemetry.addData("Dist (cm)", "%.1f", dist);
            telemetry.addData("Flywheel", flywheelOn ? "ON" : "OFF");
            telemetry.addData("Target / Current RPM", "%.0f / %.0f", targetRPM, currentRPM);
            telemetry.addData("RPM mode", autoRPM ? String.format("AUTO (trim %+.0f)", rpmTrim)
                    : "MANUAL");
            telemetry.addData("RPM model", rpmModel.describe());
            for (double[] shot : sessionShots) {
                telemetry.addData("Recorded", "{%.1f, %.0f},", shot[0], shot[1]);
            }
            telemetry.update();
        }

        flywheel.setPower(0);
        intake.setPower(0);
    }


    /** Configures the Pinpoint from the constants above. Shared with the autonomous. */
    static GoBildaPinpointDriver initPinpoint(HardwareMap hardwareMap) {
        GoBildaPinpointDriver pp = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT);
        pp.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        // Change to goBILDA_SWINGARM_POD if those are the pods on the robot.
        pp.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pp.setEncoderDirections(
                X_POD_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                Y_POD_REVERSED ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD);
        return pp;
    }

    static Pose2D startPose(boolean blue) {
        return blue
                ? new Pose2D(DistanceUnit.INCH, BLUE_START_X, BLUE_START_Y,
                        AngleUnit.DEGREES, BLUE_START_HEADING_DEG)
                : new Pose2D(DistanceUnit.INCH, RED_START_X, RED_START_Y,
                        AngleUnit.DEGREES, RED_START_HEADING_DEG);
    }

    private void setStartPose() {
        pinpoint.setPosition(startPose(blueAlliance));
    }

    /** Adds a scored shot to the regression and appends it to the log file on the Control Hub. */
    private void recordShot(double distanceIn, double rpm) {
        sessionShots.add(new double[]{distanceIn, rpm});
        double[][] all = new double[SHOT_DATA.length + sessionShots.size()][];
        System.arraycopy(SHOT_DATA, 0, all, 0, SHOT_DATA.length);
        for (int i = 0; i < sessionShots.size(); i++) all[SHOT_DATA.length + i] = sessionShots.get(i);
        rpmModel = new FlywheelRegression(all);
        try (FileWriter w = new FileWriter(SHOT_LOG_PATH, true)) {
            w.write(String.format("%.1f,%.0f%n", distanceIn, rpm));
        } catch (Exception e) {
            // Logging is best-effort; the shot is still shown in telemetry.
        }
    }

    // Copied unchanged from your ColorSensor test
    private String classify(float hue, float sat, double distCm) {
        if (distCm < 0.5 || distCm > 4.5) return "Out of range";
        if (sat < 0.4f) return "Unknown";
        if (hue >= 160 && hue <= 230) return "Blue Nectar";
        if (hue < 50 || hue > 335)    return "Red Nectar";
        if (hue >= 90 && hue <= 130)  return "Yellow Pollen";
        return "Unknown";
    }
}