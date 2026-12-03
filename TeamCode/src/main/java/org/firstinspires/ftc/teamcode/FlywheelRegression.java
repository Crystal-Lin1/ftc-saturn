package org.firstinspires.ftc.teamcode;

/**
 * Least-squares fit of flywheel RPM against distance to the hive.
 *
 * Feed it {distance, rpm} pairs from shots that scored. With 2-3 points it fits a straight line,
 * with 4 or more it fits a quadratic (rpm = a + b*d + c*d^2). Pure math, no hardware access.
 */
public class FlywheelRegression {

    private final double[] coeffs; // a, b, c
    private final double minDistance, maxDistance;
    private final int count;

    public FlywheelRegression(double[][] samples) {
        count = samples == null ? 0 : samples.length;
        double lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
        for (int i = 0; i < count; i++) {
            lo = Math.min(lo, samples[i][0]);
            hi = Math.max(hi, samples[i][0]);
        }
        minDistance = lo;
        maxDistance = hi;

        double[] fit = null;
        // Need the distances to actually differ, otherwise there is no trend to fit.
        if (count >= 2 && hi - lo > 1e-6) {
            if (count >= 4) fit = polyfit(samples, 2);
            if (fit == null) fit = polyfit(samples, 1);
        }
        coeffs = fit == null ? null : new double[]{fit[0], fit[1], fit.length > 2 ? fit[2] : 0.0};
    }

    /** False until there are at least two samples at different distances. */
    public boolean isValid() {
        return coeffs != null;
    }

    public int sampleCount() {
        return count;
    }

    /**
     * RPM for a distance. Distances outside the tested range are clamped to the nearest tested
     * distance, because the curve is not trustworthy where nobody has measured.
     */
    public double rpmFor(double distance) {
        if (coeffs == null) return 0.0;
        double d = Math.max(minDistance, Math.min(maxDistance, distance));
        return Math.max(0.0, coeffs[0] + coeffs[1] * d + coeffs[2] * d * d);
    }

    public String describe() {
        if (coeffs == null) return "need 2+ shots at different distances (have " + count + ")";
        return String.format("rpm = %.1f + %.3f*d + %.5f*d^2  (%d shots, %.0f-%.0f in)",
                coeffs[0], coeffs[1], coeffs[2], count, minDistance, maxDistance);
    }

    /** Polynomial least squares via the normal equations. Returns null if it cannot be solved. */
    private static double[] polyfit(double[][] samples, int degree) {
        int n = degree + 1;
        // Centre and scale x so the normal equations stay well conditioned.
        double mean = 0;
        for (double[] s : samples) mean += s[0];
        mean /= samples.length;
        double scale = 0;
        for (double[] s : samples) scale = Math.max(scale, Math.abs(s[0] - mean));
        if (scale < 1e-9) return null;

        double[][] m = new double[n][n + 1];
        for (double[] s : samples) {
            double x = (s[0] - mean) / scale;
            double[] pow = new double[2 * n];
            pow[0] = 1;
            for (int i = 1; i < 2 * n; i++) pow[i] = pow[i - 1] * x;
            for (int r = 0; r < n; r++) {
                for (int c = 0; c < n; c++) m[r][c] += pow[r + c];
                m[r][n] += pow[r] * s[1];
            }
        }
        // Gaussian elimination with partial pivoting.
        for (int col = 0; col < n; col++) {
            int pivot = col;
            for (int r = col + 1; r < n; r++) if (Math.abs(m[r][col]) > Math.abs(m[pivot][col])) pivot = r;
            if (Math.abs(m[pivot][col]) < 1e-9) return null;
            double[] tmp = m[col]; m[col] = m[pivot]; m[pivot] = tmp;
            for (int r = 0; r < n; r++) {
                if (r == col) continue;
                double f = m[r][col] / m[col][col];
                for (int c = col; c <= n; c++) m[r][c] -= f * m[col][c];
            }
        }
        double[] u = new double[3]; // coefficients in the scaled variable
        for (int i = 0; i < n; i++) u[i] = m[i][n] / m[i][i];

        // Convert back: x = (d - mean) / scale.
        double k = 1.0 / scale, h = -mean / scale; // x = k*d + h
        double a = u[0] + u[1] * h + u[2] * h * h;
        double b = u[1] * k + 2 * u[2] * h * k;
        double c = u[2] * k * k;
        return degree == 2 ? new double[]{a, b, c} : new double[]{a, b};
    }
}
