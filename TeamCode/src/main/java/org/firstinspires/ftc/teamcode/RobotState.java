package org.firstinspires.ftc.teamcode;

/**
 * State handed from autonomous to TeleOp. Static fields survive between OpModes as long as the
 * Robot Controller app keeps running (they are lost on a restart or power cycle).
 */
public class RobotState {
    /** True once an autonomous has left a valid field pose in the Pinpoint. */
    public static boolean poseValid = false;
    public static boolean blueAlliance = true;
}
