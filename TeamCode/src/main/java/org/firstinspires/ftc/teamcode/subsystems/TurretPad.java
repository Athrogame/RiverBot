package org.firstinspires.ftc.teamcode.subsystems;

/** A tap requests one robot-relative heading. Positive angles point left. */
public final class TurretPad {
    public enum Direction {
        FORWARD(0), RIGHT(-90), LEFT(90), BACK(180);

        public final int degrees;

        Direction(int degrees) {
            this.degrees = degrees;
        }
    }

    private boolean ready;

    // Require a release after START, a drive stop, or a diagonal press.
    public Direction read(boolean enabled, boolean up, boolean right, boolean left, boolean down) {
        int count = (up ? 1 : 0) + (right ? 1 : 0) + (left ? 1 : 0) + (down ? 1 : 0);
        if (!enabled || count == 0) {
            ready = enabled;
            return null;
        }
        boolean newPress = ready;
        ready = false;
        if (!newPress || count != 1) return null;
        if (up) return Direction.FORWARD;
        if (right) return Direction.RIGHT;
        if (left) return Direction.LEFT;
        return Direction.BACK;
    }
}
