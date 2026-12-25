package org.firstinspires.ftc.teamcode.subsystems;

/** Drive command scaling only. Measurements on the real robot determine the final limits. */
public final class PowerManager {
    public static final double SHOOTING_SCALE = 0.35;
    private static final double CHANGE_PER_SECOND = 2.0;

    private boolean shooting;
    private double drivePower = 1.0;

    // Pass a button press event, not the held button state.
    public void update(boolean togglePressed, double seconds) {
        if (togglePressed) shooting = !shooting;

        double target = shooting ? SHOOTING_SCALE : 1.0;
        // A delayed loop must not cause a large jump in wheel commands.
        double step = CHANGE_PER_SECOND * Math.min(0.05, Math.max(0, seconds));
        if (drivePower > target) {
            drivePower = Math.max(target, drivePower - step);
        } else {
            drivePower = Math.min(target, drivePower + step);
        }
    }

    public boolean isShooting() {
        return shooting;
    }

    public double getDrivePower() {
        return drivePower;
    }
}
