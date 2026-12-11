package org.firstinspires.ftc.teamcode.turret;

import org.firstinspires.ftc.teamcode.config.VisionConfig;

import java.util.ArrayList;
import java.util.List;

/**
 * Turns the visible tags of one CELL's cluster into the horizontal position of the cluster's tag
 * row center in the turret frame, plus an upright / upside-down reading.
 *
 * Only tag translations are used. The SDK relabels the Limelight's Euler angles, so orientation
 * comes from the left-to-right order of the tag IDs in the image instead.
 */
public final class CellObservation {
    private CellObservation() { }

    public enum Orientation { UPRIGHT, INVERTED, UNKNOWN }

    public static final class Result {
        /** Tag row center, turret frame: forward along the barrel and left, inches. */
        public final double forward, left;
        public final int tagCount;
        public final Orientation orientation;

        Result(double forward, double left, int tagCount, Orientation orientation) {
            this.forward = forward;
            this.left = left;
            this.tagCount = tagCount;
            this.orientation = orientation;
        }

        /** True if the reading says this CELL is the raised, scorable one. */
        public boolean raised() {
            return orientation == (VisionConfig.UPRIGHT_MEANS_RAISED ? Orientation.UPRIGHT : Orientation.INVERTED);
        }

        public boolean lowered() {
            return orientation == (VisionConfig.UPRIGHT_MEANS_RAISED ? Orientation.INVERTED : Orientation.UPRIGHT);
        }
    }

    /** Camera-space tag position to turret frame {forward, left, up}, inches. */
    public static double[] toTurret(TagSample tag) {
        double f = tag.forward, l = -tag.right, u = -tag.down;
        double pitch = Math.toRadians(VisionConfig.CAMERA_PITCH_DEG);
        double yaw = Math.toRadians(VisionConfig.CAMERA_YAW_DEG);
        double levelF = f * Math.cos(pitch) - u * Math.sin(pitch);
        double levelU = f * Math.sin(pitch) + u * Math.cos(pitch);
        double turretF = levelF * Math.cos(yaw) - l * Math.sin(yaw) + VisionConfig.CAMERA_FORWARD;
        double turretL = levelF * Math.sin(yaw) + l * Math.cos(yaw) + VisionConfig.CAMERA_LEFT;
        return new double[]{turretF, turretL, levelU};
    }

    /** Observe the cluster whose IDs start at {@code firstId}; null if none of its tags are usable. */
    public static Result observe(List<TagSample> tags, int firstId) {
        List<TagSample> used = new ArrayList<>();
        boolean[] seen = new boolean[4];
        for (TagSample tag : tags) {
            int member = tag.id - firstId;
            if (member < 0 || member > 3 || seen[member]) continue;
            double range = Math.sqrt(tag.right * tag.right + tag.down * tag.down + tag.forward * tag.forward);
            if (!Double.isFinite(range) || tag.forward <= 0
                    || range < VisionConfig.MIN_TAG_RANGE || range > VisionConfig.MAX_TAG_RANGE) continue;
            seen[member] = true;
            used.add(tag);
        }
        if (used.isEmpty()) return null;

        Orientation orientation = orientation(used, firstId);
        int n = used.size();
        double[] f = new double[n], l = new double[n], m = new double[n];
        for (int i = 0; i < n; i++) {
            double[] p = toTurret(used.get(i));
            f[i] = p[0];
            l[i] = p[1];
            m[i] = AimConfig.CLUSTER_MEMBER_X[used.get(i).id - firstId];
        }

        if (n == 1) {
            // Head-on approximation: assume the tag row is perpendicular to the line of sight.
            // Upright tags have higher members on the camera's right; inverted ones on its left.
            double range = Math.hypot(f[0], l[0]);
            if (range < 1e-6) return null;
            double sign = orientation == Orientation.INVERTED ? -1 : 1;
            double rightF = l[0] / range, rightL = -f[0] / range;
            return new Result(f[0] - sign * m[0] * rightF, l[0] - sign * m[0] * rightL, 1, orientation);
        }

        // Least-squares line through the tags, parameterized by member offset, evaluated at 0.
        double mMean = 0, fMean = 0, lMean = 0;
        for (int i = 0; i < n; i++) { mMean += m[i]; fMean += f[i]; lMean += l[i]; }
        mMean /= n; fMean /= n; lMean /= n;
        double smm = 0, smf = 0, sml = 0;
        for (int i = 0; i < n; i++) {
            double dm = m[i] - mMean;
            smm += dm * dm;
            smf += dm * (f[i] - fMean);
            sml += dm * (l[i] - lMean);
        }
        double df = smf / smm, dl = sml / smm;
        // The horizontal projection of the tag row can only be shorter than the real row.
        if (Math.hypot(df, dl) > 1.3) return null;
        return new Result(fMean - df * mMean, lMean - dl * mMean, n, orientation);
    }

    /** Pairwise vote: higher member further right in the image means the cluster reads upright. */
    static Orientation orientation(List<TagSample> tags, int firstId) {
        int upright = 0, inverted = 0;
        for (int i = 0; i < tags.size(); i++) {
            for (int j = i + 1; j < tags.size(); j++) {
                TagSample a = tags.get(i), b = tags.get(j);
                double dtx = b.txDeg - a.txDeg;
                if (!Double.isFinite(dtx) || Math.abs(dtx) < VisionConfig.UPRIGHT_MIN_TX_DEG) continue;
                if (dtx * (b.id - a.id) > 0) upright++; else inverted++;
            }
        }
        if (upright > inverted) return Orientation.UPRIGHT;
        if (inverted > upright) return Orientation.INVERTED;
        return Orientation.UNKNOWN;
    }
}
