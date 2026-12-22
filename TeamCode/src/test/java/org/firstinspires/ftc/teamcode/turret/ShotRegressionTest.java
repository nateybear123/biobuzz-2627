package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.junit.Test;
import static org.junit.Assert.*;

public class ShotRegressionTest {
    private static final double EPS = 1e-9;

    @Test public void fitsUnsortedLineAndClampsToMeasuredRange() {
        ShotRegression.Fit fit = ShotRegression.fit(new double[][]{{100, 2000}, {20, 1200}, {60, 1600}});
        assertEquals(10, fit.slope, EPS);
        assertEquals(1000, fit.intercept, EPS);
        assertEquals(1, fit.rSquared, EPS);
        assertEquals(0, fit.rmse, EPS);
        assertEquals(0, fit.maxError, EPS);
        assertEquals(1400, fit.velocityFor(40), EPS);
        assertEquals(1200, fit.velocityFor(1), EPS);
        assertEquals(2000, fit.velocityFor(200), EPS);
        assertTrue(Double.isNaN(fit.velocityFor(Double.NaN)));
    }

    @Test public void reportsErrorForNoisyMeasurements() {
        // Residuals +10, -20, +10 leave the slope and intercept unchanged.
        ShotRegression.Fit fit = ShotRegression.fit(new double[][]{{20, 1210}, {40, 1380}, {60, 1610}});
        assertEquals(10, fit.slope, EPS);
        assertEquals(1000, fit.intercept, EPS);
        assertEquals(Math.sqrt(200), fit.rmse, EPS);
        assertEquals(20, fit.maxError, EPS);
        assertEquals(1 - 600.0 / 80600, fit.rSquared, EPS);
    }

    @Test public void repeatedDistancesAreAllowedIfRangeExists() {
        ShotRegression.Fit fit = ShotRegression.fit(new double[][]{{20, 1190}, {20, 1210}, {60, 1600}});
        assertEquals(10, fit.slope, EPS);
        assertEquals(1000, fit.intercept, EPS);
    }

    @Test public void rejectsInsufficientAndInvalidData() {
        rejects(null);
        rejects(new double[][]{{20, 1000}});
        rejects(new double[][]{{20, 1000}, {20, 1200}});
        rejects(new double[][]{{Double.NaN, 1000}, {60, 1200}});
        rejects(new double[][]{{20, 1000}, {60, Double.POSITIVE_INFINITY}});
        rejects(new double[][]{{20, 1000}, {60, -1}});
        rejects(new double[][]{{20, 1000}, null});
        rejects(new double[][]{{20, 1000}, {60}});
    }

    private static void rejects(double[][] points) {
        try { ShotRegression.fit(points); fail("Expected invalid data to be rejected"); }
        catch (IllegalArgumentException expected) { }
    }

    @Test public void constantSpeedHasUndefinedRSquaredAndNegativeSlopeCannotDrive() {
        ShotRegression.Fit flat = ShotRegression.fit(new double[][]{{20, 1500}, {60, 1500}});
        assertTrue(Double.isNaN(flat.rSquared));
        assertEquals(1500, flat.velocityFor(40), EPS);
        ShotRegression.Fit negative = ShotRegression.fit(new double[][]{{20, 1500}, {60, 1000}});
        assertTrue(Double.isNaN(negative.velocityFor(40)));
    }

    @Test public void sharedVelocityLookupUsesRegressionOnlyWhenEnabled() {
        boolean enabled = ShooterConfig.USE_LINEAR_REGRESSION;
        double slope = ShooterConfig.REGRESSION_SLOPE, intercept = ShooterConfig.REGRESSION_INTERCEPT;
        double min = ShooterConfig.REGRESSION_MIN_DISTANCE, max = ShooterConfig.REGRESSION_MAX_DISTANCE;
        try {
            ShooterConfig.REGRESSION_SLOPE = 10;
            ShooterConfig.REGRESSION_INTERCEPT = 1000;
            ShooterConfig.REGRESSION_MIN_DISTANCE = 20;
            ShooterConfig.REGRESSION_MAX_DISTANCE = 100;
            ShooterConfig.USE_LINEAR_REGRESSION = true;
            assertEquals(1400, ShotTable.velocityFor(40, false), EPS);
            double aSlope = ShooterConfig.AUDIENCE_REGRESSION_SLOPE, aIntercept = ShooterConfig.AUDIENCE_REGRESSION_INTERCEPT;
            ShooterConfig.AUDIENCE_REGRESSION_SLOPE = 5;
            ShooterConfig.AUDIENCE_REGRESSION_INTERCEPT = 1300;
            assertEquals(1500, ShotTable.velocityFor(40, true), EPS); // audience CELL uses its own line
            ShooterConfig.AUDIENCE_REGRESSION_SLOPE = aSlope;
            ShooterConfig.AUDIENCE_REGRESSION_INTERCEPT = aIntercept;
            ShooterConfig.REGRESSION_SLOPE = Double.NaN;
            assertTrue(Double.isNaN(ShotTable.velocityFor(40, false)));
            ShooterConfig.USE_LINEAR_REGRESSION = false;
            assertEquals(ShotTable.interpolate(ShooterConfig.SHOT_TABLE, 40), ShotTable.velocityFor(40, false), EPS);
        } finally {
            ShooterConfig.USE_LINEAR_REGRESSION = enabled;
            ShooterConfig.REGRESSION_SLOPE = slope;
            ShooterConfig.REGRESSION_INTERCEPT = intercept;
            ShooterConfig.REGRESSION_MIN_DISTANCE = min;
            ShooterConfig.REGRESSION_MAX_DISTANCE = max;
        }
    }
}
