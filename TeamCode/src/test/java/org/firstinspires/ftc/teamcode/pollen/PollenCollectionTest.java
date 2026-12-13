package org.firstinspires.ftc.teamcode.pollen;

import java.util.ArrayList;
import java.util.List;
import java.util.Properties;
import static org.firstinspires.ftc.teamcode.pollen.PollenCollectionSequence.Kind.*;

/** Simulate the wheel mixer and hard stops from a nonzero match entry pose. */
public final class PollenCollectionTest {
    private static void check(boolean yes, String why) { if (!yes) throw new AssertionError(why); }
    private static void near(double actual, double expected, String why) {
        check(Math.abs(actual-expected) < 1.5, why + ": " + actual + " vs " + expected + " cm");
    }
    private static void edit(PollenHiveSettings.Values s, String key, double value) { s.v[s.index(key)] = value; }

    private static final class Trial {
        double forward, left, seat, endLeft, endRight, seconds, maxSwingStrafe;
        String fault;
        final List<String> phases = new ArrayList<>();
        final List<String> limited = new ArrayList<>();
        final List<Double> backoffPositions = new ArrayList<>();
        Trial(PollenCollectionSequence.Kind kind, PollenHiveSettings.Values s, double heading) {
            this(kind, s, heading, 28, false);
        }
        Trial(PollenCollectionSequence.Kind kind, PollenHiveSettings.Values s, double heading,
              double hardStop, boolean bindDrainer) {
            this(kind, s, heading, hardStop, bindDrainer, Double.POSITIVE_INFINITY);
        }
        Trial(PollenCollectionSequence.Kind kind, PollenHiveSettings.Values s, double heading,
              double hardStop, boolean bindDrainer, double sideWall) {
            final double x0 = 13, y0 = -7, dt = .02;
            double cos = Math.cos(heading), sin = Math.sin(heading);
            double[] entry = PollenFacing.routePose(x0,y0,heading);
            PollenCollectionSequence seq = new PollenCollectionSequence(kind, s, entry[0],entry[1],heading);
            String last = "";
            boolean flowerSeated = false;
            for (int i = 0; i < 15000; i++) {
                double[] p = PollenFacing.routePose(x0 + (cos*forward - sin*left)/2.54,
                        y0 + (sin*forward + cos*left)/2.54, heading);
                PollenCollectionSequence.Output o = seq.tick(i*dt,p[0],p[1],p[2],true);
                if (o.fault != null) {
                    fault = o.fault;
                    off(o);
                    return;
                }
                if (o.contactLimit != null) {
                    check(o.forward == 0 && o.strafe == 0 && o.turn == 0, "Drive live at contact limit");
                    check(o.contactLimit.contains("no_progress_s="), "Missing contact diagnostics");
                    limited.add(o.phase);
                    flowerSeated = o.phase.equals("Approach flower") || o.phase.equals("Seat drainer")
                            || flowerSeated;
                }
                if (flowerSeated) check(!o.phase.equals("Seat drainer") || o.forward == 0,
                        "Continued pushing after flower contact");
                if (!last.equals(o.phase)) {
                    phases.add(o.phase);
                    if (o.phase.equals("Left 1")) seat = forward;
                    if (last.equals("Left 1")) endLeft = left;
                    if (last.equals("Right 1")) endRight = left;
                    if (last.startsWith("Back off ")) backoffPositions.add(forward);
                    last = o.phase;
                }
                if (o.done) {
                    seconds = i * dt;
                    off(o);
                    off(seq.tick(400,0,0,0,false));
                    return;
                }
                if (o.phase.startsWith("Left ") || o.phase.startsWith("Right "))
                    maxSwingStrafe = Math.max(maxSwingStrafe, Math.abs(o.strafe));
                check(o.intake == s.get("rollerPower"), "Intake dropped in " + o.phase);
                check(o.drainerDown == (kind == FLOWER), "Drainer state in " + o.phase);
                double[] w = PollenFacing.wheelPowers(o.forward,o.strafe,o.turn);
                forward += (w[0]+w[1]+w[2]+w[3])/4 * 95*dt;
                if (!bindDrainer || !o.phase.equals("Center drainer"))
                    left += (-w[0]+w[1]+w[2]-w[3])/4 * 95*dt;
                if (bindDrainer && (o.phase.startsWith("Left ") || o.phase.startsWith("Right ")))
                    left = Math.max(-1.5, Math.min(left, 1.5));
                forward = Math.min(forward, hardStop);
                left = sideWall >= 0 ? Math.min(left, sideWall) : Math.max(left, sideWall);
            }
            throw new AssertionError("Never finished: " + last);
        }
    }
    private static void off(PollenCollectionSequence.Output o) {
        check(o.forward == 0 && o.strafe == 0 && o.turn == 0 && o.intake == 0 && !o.drainerDown, "Outputs live after stop");
    }
    private static void expectInvalid(PollenCollectionSequence.Kind kind, PollenHiveSettings.Values s) {
        try { PollenCollectionSequence.validate(kind,s); }
        catch (IllegalArgumentException expected) { return; }
        throw new AssertionError("Invalid profile accepted");
    }

    public static void main(String[] args) {
        PollenHiveSettings.Values g = PollenCollectionSequence.settings(FLOWER);
        Properties oldProfile = new Properties();
        oldProfile.setProperty("sideLimit", "2.54");
        oldProfile.setProperty("intake", "0.5");
        check(g.load(oldProfile).contains("sideLimit") && g.get("rollerPower") == 1,
                "An old hidden setting cannot change roller power");
        g.set("rollerPower", .65);
        check(new Trial(FLOWER, g, -1.4).fault == null, "Reduced roller trial completes");

        PollenHiveSettings.Values f = PollenCollectionSequence.settings(FLOWER);
        Trial flower = new Trial(FLOWER,f,-1.4);
        // 2026-11-19: with the normal slow-down the 3.5 cm swings never passed ~0.3 power.
        check(flower.maxSwingStrafe >= .5, "Flower swings reach well past 0.3 power: " + flower.maxSwingStrafe);
        check(flower.fault == null && flower.phases.contains("Finish ingesting"), "Flower runs through final intake dwell");
        near(flower.seat,28,"Seated at actual wall");
        near(flower.endLeft,3.5,"First left swing");
        near(flower.endRight,-3.5,"First right swing");
        near(flower.forward,flower.seat-18,"Flower exit relative to actual contact");
        near(flower.left,0,"Centered on exit");
        check(flower.phases.indexOf("Right 3") < flower.phases.indexOf("Withdraw drainer")
                && flower.phases.contains("Right 3") && !flower.phases.contains("Left 4"), "Three wiggles");
        check(flower.phases.contains("Ingest forward 2") && !flower.phases.contains("Ingest forward 3"), "Two cleanup cycles");
        check(flower.limited.equals(java.util.Collections.singletonList("Seat drainer")), "Normal flower run needs seat contact");
        Trial early = new Trial(FLOWER,f,-1.4,8,false);
        check(early.limited.equals(java.util.Collections.singletonList("Approach flower"))
                && !early.phases.contains("Seat drainer") && early.phases.contains("Right 3"),
                "Blocked approach should skip the final push and drain");
        near(early.seat,8,"Shake starts at early contact");
        near(early.forward,8-18,"Withdraw from early contact");
        Trial deeper = new Trial(FLOWER,f,-1.4,45,false);
        check(deeper.fault == null && deeper.limited.equals(java.util.Collections.singletonList("Seat drainer")),
                "Seating continues past the nominal depth to reach the flower");
        near(deeper.seat,45,"Swing from deeper contact");
        Trial bound = new Trial(FLOWER,f,-1.4,28,true);
        check(bound.limited.size() == 8 && bound.limited.contains("Center drainer")
                && bound.phases.contains("Ingest forward 2") && bound.seconds < 15, "Bound swings and center should withdraw");
        edit(f,"amplitude",5);
        edit(f,"shakePower",.15);
        Trial wide = new Trial(FLOWER,f,-1.4);
        check(wide.fault == null && wide.phases.contains("Right 3"), "Tuned lateral swing completes");
        near(wide.endLeft,5,"Adjusted left swing");
        near(wide.endRight,-5,"Adjusted right swing");
        check(Math.abs(bound.left + 1.5) < .4, "Withdrawal should stay aligned with the constrained drainer");
        edit(f,"shakes",0);
        edit(f,"repeats",0);
        edit(f,"hold",0);
        Trial withdraw = new Trial(FLOWER,f,0);
        check(!withdraw.phases.contains("Left 1") && !withdraw.phases.contains("Ingest forward 1")
                && withdraw.phases.contains("Withdraw drainer"), "Withdrawal with zero repeats");

        PollenCollectionSequence seq = new PollenCollectionSequence(FLOWER,f,0,0,0);
        check(seq.tick(0,0,0,0,true).drainerDown,"Lower on START");
        off(seq.stop());
        off(seq.tick(.02,0,0,0,true));
        seq = new PollenCollectionSequence(FLOWER,g,0,0,0);
        seq.tick(0,0,0,0,true);
        PollenCollectionSequence.Output stalled = seq.tick(.4,0,0,0,true);
        check(stalled.fault != null,"Loop stall");
        off(stalled);
        off(seq.tick(.42,0,0,0,true));
        seq = new PollenCollectionSequence(FLOWER,f,0,0,0);
        PollenCollectionSequence.Output lost = seq.tick(0,0,0,0,false);
        check(lost.fault != null,"Pinpoint fault");
        off(lost);
        edit(f,"repeats",1);
        edit(f,"stroke",f.get("back"));
        expectInvalid(FLOWER,f);
        edit(g,"repeats",1.5);
        expectInvalid(FLOWER,g);
        System.out.println("Collection practice: flower, rotated entry, stop/fault and profile checks passed");
    }
}
