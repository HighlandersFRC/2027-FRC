package first.robot.auto;

import first.robot.Constants;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public final class SwerveSample {
    public final double t, x, y, heading, vx, vy, omega, ax, ay, alpha;

    public SwerveSample(double t, double x, double y, double heading, double vx, double vy,
            double omega, double ax, double ay, double alpha) {
        this.t = t; this.x = x; this.y = y; this.heading = heading;
        this.vx = vx; this.vy = vy; this.omega = omega;
        this.ax = ax; this.ay = ay; this.alpha = alpha;
    }

    public Pose2d getPose() { return new Pose2d(x, y, Rotation2d.fromRadians(heading)); }

    public SwerveSample interpolate(SwerveSample other, double fraction) {
        return new SwerveSample(MathUtil.lerp(t, other.t, fraction),
                MathUtil.lerp(x, other.x, fraction), MathUtil.lerp(y, other.y, fraction),
                heading + MathUtil.angleModulus(other.heading - heading) * fraction,
                MathUtil.lerp(vx, other.vx, fraction), MathUtil.lerp(vy, other.vy, fraction),
                MathUtil.lerp(omega, other.omega, fraction), MathUtil.lerp(ax, other.ax, fraction),
                MathUtil.lerp(ay, other.ay, fraction), MathUtil.lerp(alpha, other.alpha, fraction));
    }

    public SwerveSample flipped() {
        return new SwerveSample(t, Constants.Field.FIELD_LENGTH_METERS - x,
                Constants.Field.FIELD_WIDTH_METERS - y, heading + Math.PI,
                -vx, -vy, omega, -ax, -ay, alpha);
    }

    public SwerveSample mirrorY() {
        return new SwerveSample(t, x, Constants.Field.FIELD_WIDTH_METERS - y, -heading,
                vx, -vy, -omega, ax, -ay, -alpha);
    }
}
