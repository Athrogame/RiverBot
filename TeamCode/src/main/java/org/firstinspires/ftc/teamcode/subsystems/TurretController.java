package org.firstinspires.ftc.teamcode.subsystems;

/** Robot-relative angles, positive left. Limits are safe travel bounds, not hard stops. */
public final class TurretController {
    private static final double TOLERANCE = 2.0;   // degrees
    private static final double MAX_POWER = 0.25;  // provisional, tune at low speed
    private static final double KP = 0.012;
    private static final double MAX_DISAGREEMENT = 5.0;

    // A shaft encoder repeats once per revolution. Count turns, including across zero.
    static final class Encoder {
        private double previous;
        double turns;

        void zero(double fraction) {
            previous = fraction;
            turns = 0;
        }

        boolean sample(double fraction) {
            double delta = fraction - previous;
            previous = fraction;
            if (delta > 0.5) delta -= 1;
            if (delta < -0.5) delta += 1;
            if (Math.abs(delta) > 0.30) return false;
            turns += delta;
            return true;
        }
    }

    private final Encoder first = new Encoder();
    private final Encoder second = new Encoder();
    private final double ratio1, ratio2, minDeg, maxDeg;
    private boolean homed, moving, fault;
    private double angle, target, elapsed, bestError, noProgress;
    private String status = "Align forward, then press Y";

    // Ratios are signed encoder revolutions per full turret revolution.
    public TurretController(double ratio1, double ratio2, double minDeg, double maxDeg) {
        this.ratio1 = ratio1;
        this.ratio2 = ratio2;
        this.minDeg = minDeg;
        this.maxDeg = maxDeg;
    }

    public boolean calibrated() {
        return Double.isFinite(ratio1) && Double.isFinite(ratio2) && ratio1 != 0 && ratio2 != 0
                && Double.isFinite(minDeg) && Double.isFinite(maxDeg) && minDeg < 0 && maxDeg > 0;
    }

    private double fail(String reason) {
        fault = true;
        moving = false;
        status = reason + " - recheck and restart";
        return 0;
    }

    private double rearAngle() {
        boolean left = maxDeg >= 180;
        boolean right = minDeg <= -180;
        if (left && right) return angle < 0 ? -180 : 180;
        if (left) return 180;
        if (right) return -180;
        return Double.NaN;
    }

    /** Read both fractions every loop, even while idle, to keep shaft turn counts valid. */
    public double update(double a, double b, double dt, boolean enabled, boolean zero,
                         TurretPad.Direction request) {
        if (fault) return 0;
        if (!(a >= 0 && a <= 1 && b >= 0 && b <= 1)) return fail("Invalid feedback");
        if (!homed) {
            if (enabled && zero && request == null) {
                if (a == 0 || a == 1 || b == 0 || b == 1) {
                    status = "Check feedback at forward - signal at rail";
                    return 0;
                }
                first.zero(a);
                second.zero(b);
                homed = true;
                status = calibrated() ? "Forward zero set" : "Measurement only - set calibration";
            } else if (request != null) {
                status = request + " blocked - align forward and press Y";
            }
            return 0;
        }
        if (!(dt >= 0 && dt <= 0.10)) return fail("Feedback gap");
        if (!first.sample(a) || !second.sample(b)) return fail("Encoder jump");
        if (!calibrated()) {
            if (request != null) status = request + " blocked - set calibration";
            return 0;
        }

        double angle1 = first.turns * 360 / ratio1;
        double angle2 = second.turns * 360 / ratio2;
        if (!Double.isFinite(angle1) || !Double.isFinite(angle2)
                || Math.abs(angle1 - angle2) > MAX_DISAGREEMENT) return fail("Encoders disagree");
        if (Math.min(angle1, angle2) < minDeg || Math.max(angle1, angle2) > maxDeg)
            return fail("Travel limit");
        angle = (angle1 + angle2) / 2;

        if (!enabled) {
            moving = false;
            status = "Stopped - tap D-pad to resume";
            return 0;
        }
        if (request != null) {
            // Never wrap the error through a cable stop. Rear may be reachable on only one side.
            target = request == TurretPad.Direction.BACK ? rearAngle() : request.degrees;
            if (!Double.isFinite(target) || target < minDeg || target > maxDeg) {
                moving = false;
                status = request + " outside safe travel";
                return 0;
            }
            moving = true;
            status = "Seeking " + request;
            elapsed = noProgress = 0;
            bestError = Math.abs(target - angle);
        }
        if (!moving) return 0;

        double error = target - angle;
        if (Math.abs(error) <= TOLERANCE) {
            moving = false;
            status = "At target";
            return 0;
        }
        elapsed += dt;
        noProgress += dt;
        if (Math.abs(error) < bestError - 0.5) {
            bestError = Math.abs(error);
            noProgress = 0;
        }
        if (Math.abs(error) > bestError + 5) return fail("Wrong direction");
        if (noProgress >= 0.6 || elapsed >= 8) return fail("Move timed out");
        return Math.max(-MAX_POWER, Math.min(MAX_POWER, KP * error));
    }

    public String status() { return status; }
    public double angle() { return homed && calibrated() && !fault ? angle : Double.NaN; }
    public double turns1() { return first.turns; }
    public double turns2() { return second.turns; }
}
