package org.firstinspires.ftc.teamcode;

/**
 * Heading controller that points the chassis (or shooter) at a field target.
 *
 * Pure math with no hardware access, so it can be tested off the robot.
 * Coordinates: any consistent length unit, heading in radians, 0 = facing +X,
 * counter-clockwise positive (matches the goBILDA Pinpoint).
 */
public class HiveAim {

    private boolean hasLast = false;
    private double lastError = 0.0;
    private long lastNanos = 0L;

    /** Heading the robot must hold so the shooter points at the target. */
    public static double targetHeading(double x, double y, double targetX, double targetY,
                                       double shooterOffsetRad) {
        return Math.atan2(targetY - y, targetX - x) - shooterOffsetRad;
    }

    /** Shortest signed angle from heading to target, in (-pi, pi]. Positive = turn counter-clockwise. */
    public static double headingError(double targetHeading, double heading) {
        double e = (targetHeading - heading) % (2.0 * Math.PI);
        if (e > Math.PI) e -= 2.0 * Math.PI;
        if (e <= -Math.PI) e += 2.0 * Math.PI;
        return e;
    }

    /** Call when auto-aim is released so the derivative term starts fresh next time. */
    public void reset() {
        hasLast = false;
    }

    /**
     * @return turn power in the drive code's convention: positive spins the robot CLOCKWISE
     *         (left wheels forward, right wheels backward). Zero once inside the tolerance.
     */
    public double update(double errorRad, long nowNanos, double kP, double kD, double kS,
                         double maxTurn, double toleranceRad) {
        double dErr = 0.0;
        if (hasLast) {
            double dt = (nowNanos - lastNanos) / 1e9;
            if (dt > 1e-4) dErr = headingError(errorRad, lastError) / dt;
        }
        hasLast = true;
        lastError = errorRad;
        lastNanos = nowNanos;

        if (Math.abs(errorRad) <= toleranceRad) return 0.0;

        double ccw = kP * errorRad + kD * dErr + Math.signum(errorRad) * kS;
        ccw = Math.max(-maxTurn, Math.min(maxTurn, ccw));
        return -ccw;
    }
}
