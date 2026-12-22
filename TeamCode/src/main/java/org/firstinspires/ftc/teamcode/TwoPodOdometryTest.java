package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "2-Pod + IMU Test", group = "Test")
public class TwoPodOdometryTest extends LinearOpMode {

    // Adjust to match your pod wheel diameter and encoder resolution
    static final double TICKS_PER_REV = 2000.0;
    static final double WHEEL_DIAMETER_IN = 1.88976; // 48mm
    static final double INCHES_PER_TICK = (Math.PI * WHEEL_DIAMETER_IN) / TICKS_PER_REV;

    @Override
    public void runOpMode() {
        DcMotorEx forwardPod = hardwareMap.get(DcMotorEx.class, "leftFront");
        DcMotorEx strafePod = hardwareMap.get(DcMotorEx.class, "rightFront");
        IMU imu = hardwareMap.get(IMU.class, "imu");

        // Set this to match how your Control Hub is mounted on the robot
        IMU.Parameters imuParams = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        );
        imu.initialize(imuParams);

        forwardPod.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        strafePod.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        forwardPod.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        strafePod.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        waitForStart();
        imu.resetYaw();

        while (opModeIsActive()) {
            // Flip sign (-1) here if a pod counts negative when moving forward/left
            double forwardIn = forwardPod.getCurrentPosition() * INCHES_PER_TICK;
            double strafeIn = strafePod.getCurrentPosition() * INCHES_PER_TICK;
            double headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);

            telemetry.addData("Forward Pod (in)", "%.2f", forwardIn);
            telemetry.addData("Strafe Pod (in)", "%.2f", strafeIn);
            telemetry.addData("IMU Heading (deg)", "%.2f", headingDeg);
            telemetry.update();
        }
    }
}