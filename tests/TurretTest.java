import org.firstinspires.ftc.teamcode.subsystems.TurretController;
import org.firstinspires.ftc.teamcode.subsystems.TurretPad;
import org.firstinspires.ftc.teamcode.subsystems.TurretPad.Direction;
import static org.firstinspires.ftc.teamcode.subsystems.TurretPad.Direction.*;

// Desktop test only. These synthetic gear ratios and travel limits are not robot settings.
public class TurretTest {
    static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }

    static double wrap(double value) { return value - Math.floor(value); }

    static double sample(TurretController c, double angle, Direction request) {
        return c.update(wrap(0.8 + angle * 4 / 360), wrap(0.2 - angle * 4 / 360),
                0.02, true, false, request);
    }

    static TurretController start(double low, double high) {
        TurretController c = new TurretController(4, -4, low, high);
        check(sample(c, 0, LEFT) == 0, "cannot move before zero");
        check(c.update(0.8, 0.2, 0.02, true, true, null) == 0, "zero must not move");
        return c;
    }

    static double move(TurretController c, double from, Direction request, double goal) {
        double angle = from;
        for (int i = 0; i < 400; i++) {
            double power = sample(c, angle, i == 0 ? request : null);
            check(Math.abs(power) <= 0.25, "power cap");
            if (power == 0) {
                check(Math.abs(goal - angle) <= 2.0 && c.status().equals("At target"), c.status());
                return angle;
            }
            angle += power * 8;
        }
        throw new AssertionError("timed out");
    }

    static Direction read(TurretPad pad, boolean enabled, int mask) {
        return pad.read(enabled, (mask&1)!=0, (mask&2)!=0, (mask&4)!=0, (mask&8)!=0);
    }

    public static void main(String[] args) {
        TurretPad pad = new TurretPad();
        check(read(pad, true, 8) == null, "held during start");
        for (int i=0; i<16; i++) {
            read(pad,true,0);
            Direction expected = i==1 ? FORWARD : i==2 ? RIGHT : i==4 ? LEFT : i==8 ? BACK : null;
            check(read(pad,true,i) == expected, "D-pad mask " + i);
            check(read(pad,true,i) == null, "held");
            read(pad,false,0);
            check(read(pad,true,i) == null, "stop interlock");
        }
        TurretController c = start(-190,190);
        double pos = move(c, 0, RIGHT, -90);
        pos = move(c, pos, BACK, -180);
        pos = move(c, pos, FORWARD, 0);
        pos = move(c, pos, LEFT, 90);
        move(c, pos, BACK, 180);
        move(start(-105,190), 0, BACK, 180);
        move(start(-190,105), 0, BACK, -180);
        c = start(-110,110);
        check(sample(c,0,LEFT) > 0, "moving before cancellation");
        check(sample(c,0,BACK) == 0 && sample(c,0,null) == 0, "rear blocked");
        check(sample(start(-80,80),0,LEFT) == 0, "side blocked");
        c = start(-110,110);
        sample(c,0,LEFT);
        check(c.update(.8,.2,.02,false,false,null)==0 && sample(c,0,null)==0,"B stop");
        check(c.update(.8,.2,.02,true,true,null)==0, "second Y ignored");
        c = start(-100,100);
        sample(c,0,LEFT);
        for (int i=0;i<35;i++) sample(c,0,null);
        check(c.status().contains("timed out") && sample(c,0,LEFT)==0,"stall latch");
        c = start(-100,100);
        sample(c,0,LEFT);
        check(sample(c,-6,null)==0 && c.status().contains("Wrong direction"),"reversed drive");
        c = start(-100,100);
        check(c.update(.8,.3,.02,true,false,LEFT)==0 && c.status().contains("disagree"), "mismatch");
        c = start(-100,100);
        check(c.update(.8,.2,.2,true,false,LEFT)==0 && c.status().contains("gap"), "slow loop");
        c = start(-100,100);
        check(c.update(.4,.2,.02,true,false,LEFT)==0 && c.status().contains("jump"), "bad sample");
        c = start(-100,100);
        check(c.update(Double.NaN,.2,.02,true,false,LEFT)==0 && c.status().contains("Invalid"), "invalid input");
        c = start(-95,95);
        for (int i=0;i<=96;i+=4) sample(c,i,null);
        check(c.status().contains("Travel limit"),"limit fault");
        c = new TurretController(0,0,0,0);
        c.update(.8,.2,.02,true,true,null);
        for (int i=0;i<=90;i++) check(sample(c,i,LEFT)==0,"locked until calibrated");
        check(Math.abs(c.turns1()-1)<1e-6 && Math.abs(c.turns2()+1)<1e-6,"wrap calibration");
        System.out.println("PASS D-pad, both encoders, angle limits, all headings, B stop and fault tests");
    }
}
