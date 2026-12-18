package org.firstinspires.ftc.teamcode.control;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.utils.Pair;

/**
 * Anisotropic braking model. Each BODY axis (x forward, y left) decays independently with
 *   dv/dt = -v / (b + 2 a v)       (linear drag b, quadratic drag a, per axis)
 * which has the exact solution, from speed v0 on that axis:
 *   v(t) = (b / 2a) * W( (2a/b) v0 * exp((2a/b) v0 - t/b) )          (W = Lambert W)
 *   x(t) = b (v0 - v) + a (v0^2 - v^2)
 * so the stopping distance on an axis is b v0 + a v0^2. That matches getBrakeDisplacement's
 * per-axis  linear*v + quadratic*v|v|,  so a_axis = quadratic coefficient, b_axis = linear coefficient.
 *
 * Because the axes decay at different rates, the velocity direction rotates while braking: the
 * path is curved, so project in the body frame and rotate the result into the field frame.
 *
 * Voltage compensation: each axis has a drag scale k = measuredTopSpeed / nominalTopSpeed
 * (both drag terms scale by 1/k, equivalently time runs k times faster).
 */
public class AnisotropicLambertApproximator {
    /** A measured top speed below this fraction of nominal means the robot never really got up to speed. */
    private static final double MIN_VALID_FRACTION = 0.5;

    public static double DEFAULT_DT = 0.5;

    private final Axis x;
    private final Axis y;

    /** Isotropic convenience constructor. */
    public AnisotropicLambertApproximator(double a, double b, double v0) {
        this(a, b, v0, a, b, v0);
    }

    public AnisotropicLambertApproximator(double ax, double bx, double v0x, double ay, double by, double v0y) {
        x = new Axis(ax, bx, v0x);
        y = new Axis(ay, by, v0y);
    }

    private static class Axis {
        final double a;
        final double b;
        final double v0;
        double k = 1.0;

        Axis(double a, double b, double v0) {
            this.a = a;
            this.b = b;
            this.v0 = v0;
        }

        /** Speed after braking for dt seconds from speed v (v >= 0). */
        double velocityAfter(double v, double dt) {
            if (v <= 0) return 0;
            if (a < 1e-9) return v * Math.exp(-dt * k / b); // no quadratic term: pure exponential decay
            double alpha = 2.0 * a / b;
            double w0 = alpha * v;
            double arg = w0 * Math.exp(w0 - dt * k / b);
            return lambertW(arg) / alpha;
        }

        /** Distance covered while slowing from v to vNext (both >= 0). */
        double distance(double v, double vNext) {
            return (b * (v - vNext) + a * (v * v - vNext * vNext)) / k;
        }

        void setTopSpeed(double measured) {
            if (measured < MIN_VALID_FRACTION * v0) return; // not a real top-speed sample: keep the last k
            k = Math.max(0.5, Math.min(1.5, measured / v0));
        }
    }

    /** Principal branch W_0 via Halley's method. */
    public static double lambertW(double x) {
        if (x < 0 && x < -1.0 / Math.E) return Double.NaN;

        double w = x > 1.0 ? Math.log(x) - Math.log(Math.log(x)) : x;
        if (w < 0) w = 0.0;

        for (int i = 0; i < 3; i++) {
            double ew = Math.exp(w);
            double f = w * ew - x;
            double num = 2.0 * ew * (1.0 + w);

            double delta = f / (num - (f / (w + 1.0)));
            w -= delta;

            if (Math.abs(delta) < 1e-15) break;
        }
        return w;
    }

    private static Pair<Double, Double> step(Axis axis, double v, double dt) {
        double sign = Math.signum(v);
        double speed = Math.abs(v);
        double next = axis.velocityAfter(speed, dt);
        return Pair.of(sign * axis.distance(speed, next), sign * next);
    }

    /**
     * Projects a BODY-frame velocity forward by dt seconds of braking (dt >= 0).
     * @return (body-frame displacement, body-frame velocity)
     */
    public Pair<Vector2D, Vector2D> project(Vector2D bodyVel, double dt) {
        dt = Math.max(0, dt);
        Pair<Double, Double> px = step(x, bodyVel.x(), dt);
        Pair<Double, Double> py = step(y, bodyVel.y(), dt);
        return Pair.of(
                Vector2D.cartesian(px.first(), py.first()),
                Vector2D.cartesian(px.second(), py.second()));
    }

    public Pair<Vector2D, Vector2D> project(Vector2D bodyVel) {
        return project(bodyVel, DEFAULT_DT);
    }

    /** added by Jacob **/
    public Pair<Vector2D, Vector2D> predict(
            Pose currentPose,
            Vector2D fieldVelocity,
            double dt
    ) {
        Vector2D bodyVelocity = fieldVelocity.rotate(-currentPose.heading());

        Pair<Vector2D, Vector2D> projection = project(bodyVelocity, dt);

        Vector2D fieldDisplacement = projection.first().rotate(currentPose.heading());
        Vector2D futureVelocity = projection.second().rotate(currentPose.heading());

        Vector2D futurePosition = Vector2D.cartesian(
                currentPose.x() + fieldDisplacement.x(),
                currentPose.y() + fieldDisplacement.y()
        );

        return Pair.of(futurePosition, futureVelocity);
    }

    /** Body-frame displacement until the robot has fully stopped (same structure as getBrakeDisplacement). */
    public Vector2D stopDisplacement(Vector2D bodyVel) {
        return Vector2D.cartesian(
                Math.signum(bodyVel.x()) * x.distance(Math.abs(bodyVel.x()), 0),
                Math.signum(bodyVel.y()) * y.distance(Math.abs(bodyVel.y()), 0));
    }

    /**
     * Voltage compensation: measured top speed per BODY axis (e.g. the peak |vx|, |vy| since the last shot).
     * An axis whose value is under 70% of its nominal top speed is ignored and keeps its previous scale.
     */
    public void setTopSpeed(double vx, double vy) {
        x.setTopSpeed(vx);
        y.setTopSpeed(vy);
    }

    /** Back to the nominal voltage assumption (k = 1 on both axes). */
    public void resetVoltageScale() {
        x.k = 1.0;
        y.k = 1.0;
    }

    public Vector2D getVoltageScale() {
        return Vector2D.cartesian(x.k, y.k);
    }

    public void setDefaultDt(double defaultDt) {
        DEFAULT_DT = defaultDt;
    }
}