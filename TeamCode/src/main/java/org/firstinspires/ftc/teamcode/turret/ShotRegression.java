package org.firstinspires.ftc.teamcode.turret;

/** Ordinary least-squares fit: ticks/second = slope * distanceInches + intercept. */
public final class ShotRegression {
    private ShotRegression() { }

    public static final class Fit {
        public final int count;
        public final double slope, intercept, minDistance, maxDistance, rSquared, rmse, maxError;

        private Fit(int count, double slope, double intercept, double min, double max,
                    double rSquared, double rmse, double maxError) {
            this.count = count;
            this.slope = slope;
            this.intercept = intercept;
            minDistance = min;
            maxDistance = max;
            this.rSquared = rSquared;
            this.rmse = rmse;
            this.maxError = maxError;
        }

        public double velocityFor(double distance) {
            return predict(slope, intercept, minDistance, maxDistance, distance);
        }
    }

    /** Reject bad samples rather than silently changing the fitted data set. */
    public static Fit fit(double[][] points) {
        if (points == null || points.length < 2)
            throw new IllegalArgumentException("Record at least two distances");
        double meanX = 0, meanY = 0, min = Double.POSITIVE_INFINITY, max = 0;
        int n = 0;
        for (double[] p : points) {
            if (p == null || p.length != 2 || !Double.isFinite(p[0]) || p[0] <= 0
                    || !Double.isFinite(p[1]) || p[1] <= 0)
                throw new IllegalArgumentException("Samples need positive finite inches and ticks/s");
            n++;
            meanX += (p[0] - meanX) / n;
            meanY += (p[1] - meanY) / n;
            min = Math.min(min, p[0]);
            max = Math.max(max, p[0]);
        }
        double xx = 0, xy = 0, yy = 0;
        for (double[] p : points) {
            double dx = p[0] - meanX, dy = p[1] - meanY;
            xx += dx * dx;
            xy += dx * dy;
            yy += dy * dy;
        }
        if (max - min < 1e-6 || !Double.isFinite(xx) || xx <= 0)
            throw new IllegalArgumentException("Samples need different distances");
        double slope = xy / xx, intercept = meanY - slope * meanX;
        if (!Double.isFinite(slope) || !Double.isFinite(intercept))
            throw new IllegalArgumentException("Fit is not finite");
        double squaredError = 0, maxError = 0;
        for (double[] p : points) {
            double error = p[1] - (slope * p[0] + intercept);
            squaredError += error * error;
            maxError = Math.max(maxError, Math.abs(error));
        }
        // R² is undefined when every recorded speed is the same.
        return new Fit(n, slope, intercept, min, max, yy > 0 ? 1 - squaredError / yy : Double.NaN,
                Math.sqrt(squaredError / n), maxError);
    }

    /** No extrapolation beyond calibrated distances; invalid coefficients produce no command. */
    public static double predict(double slope, double intercept, double min, double max, double distance) {
        if (!Double.isFinite(slope) || slope < 0 || !Double.isFinite(intercept)
                || !Double.isFinite(min) || !Double.isFinite(max) || min <= 0 || max <= min
                || !Double.isFinite(distance) || distance <= 0) return Double.NaN;
        double low = slope * min + intercept, high = slope * max + intercept;
        if (!Double.isFinite(low) || !Double.isFinite(high) || low <= 0 || high <= 0) return Double.NaN;
        return slope * Math.max(min, Math.min(max, distance)) + intercept;
    }
}
