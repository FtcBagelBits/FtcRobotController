package org.firstinspires.ftc.teamcode.pollen;

import java.util.*;

/** Computer-only regression tests. Synthetic observations and a simple drivetrain are NOT field validation. */
public final class PollenHiveTest {
    private static int checks;
    private static void check(boolean ok,String why) { checks++; if(!ok) throw new AssertionError(why); }
    /** Test mount: lens 14 in, camera tilted up 35 deg, centered. */
    static final IsHiveReadyForShot.Mount M=new IsHiveReadyForShot.Mount(14,35,0,49.7,35.6,3,12.5);
    /** Camera-space tag for a tag at this height (in), this far to the side (in, + = camera right)
     * and this far away horizontally (in), seen through mount m. Inverse of Mount.heightIn. */
    static IsHiveReadyForShot.Tag tag(int id,double heightIn,double sideIn,double distIn,IsHiveReadyForShot.Mount m) {
        double a=Math.toRadians(m.tiltUpDeg),rise=(heightIn-m.lensHeightIn)*.0254,d=distIn*.0254;
        return new IsHiveReadyForShot.Tag(id,(sideIn-m.sidewaysCorrectionIn)*.0254,d*Math.sin(a)-rise*Math.cos(a),d*Math.cos(a)+rise*Math.sin(a));
    }
    /** Red primary view: our cell 34-37 straight behind, plus one blue tag 25 in to the side. */
    static IsHiveReadyForShot.Frame frame(double stamp,boolean up) { return frame(stamp,up?49.7:35.6,M); }
    private static IsHiveReadyForShot.Frame frame(double stamp,double h,IsHiveReadyForShot.Mount m) {
        return new IsHiveReadyForShot.Frame(stamp,tag(34,h,-6.9,40,m),tag(35,h,-2.3,40,m),tag(36,h,2.3,40,m),
            tag(37,h,6.9,40,m),tag(42,49.7,25,40,m));
    }
    static IsHiveReadyForShot hive() { return new IsHiveReadyForShot(M); }
    /** A launcher still spinning up, whatever the default target is. */
    private static final double SLOW=.9*1020;
    private static void classifier() {
        check(IsHiveReadyForShot.clusterOf(30)==30&&IsHiveReadyForShot.clusterOf(37)==34&&IsHiveReadyForShot.clusterOf(45)==42
            &&IsHiveReadyForShot.clusterOf(29)<0&&IsHiveReadyForShot.clusterOf(46)<0,"Tag IDs map to cells");
        IsHiveReadyForShot.Tag t=tag(35,49.7,-2,40,M);
        check(Math.abs(M.heightIn(t)-49.7)<1e-9,"Height formula inverts");
        check(Math.abs(IsHiveReadyForShot.solveTiltDeg(t,49.7,14)-35)<1e-9,"Tilt solve inverts");
        for(double d:new double[]{25,40,60}) check(Math.abs(M.heightIn(tag(35,49.7,0,d,M))-49.7)<1e-9,"Height does not depend on distance");
        // v57: camera raised from 11.75 to 15.5 in, same tilt. With the new lens default, the raised
        // camera reads the same tag heights and camera distance the old mount read.
        IsHiveReadyForShot.Mount oldM=new IsHiveReadyForShot.Mount(11.75,31.6,0,50.7,35.6,3,12.5),
            newM=IsHiveReadyForShot.Mount.from(new PollenHiveSettings.Values(PollenHiveSettings.CAMERA,false));
        check(newM.lensHeightIn==15.5&&newM.tiltUpDeg==oldM.tiltUpDeg,"Lens default 15.5 in, tilt unchanged");
        for(double d:new double[]{30,50,80}) {
            IsHiveReadyForShot.Tag seenOld=tag(35,50.7,-2,d,oldM),seenNew=tag(35,50.7,-2,d,newM);
            IsHiveReadyForShot.Frame fo=new IsHiveReadyForShot.Frame(1,seenOld),fn=new IsHiveReadyForShot.Frame(1,seenNew);
            check(Math.abs(newM.heightIn(seenNew)-oldM.heightIn(seenOld))<1e-9,"Raised camera: same tag height");
            check(Math.abs(oldM.heightIn(seenNew)-(50.7-3.75))<1e-9,"Old lens setting would read 3.75 in low");
            check(Math.abs(PollenHiveAim.bearing(fn,newM).distanceIn-PollenHiveAim.bearing(fo,oldM).distanceIn)<1e-9,"Raised camera: same distance");
        }
        check(M.classify(51)==IsHiveReadyForShot.State.UP&&M.classify(37)==IsHiveReadyForShot.State.DOWN
            &&M.classify(42.6)==IsHiveReadyForShot.State.UNKNOWN,"Bands: UP, DOWN, between = UNKNOWN");
        IsHiveReadyForShot h=hive();
        check(!h.isHiveReadyForShot(0),"Starts unknown");
        for(int i=1;i<=12;i++) h.update(frame(i,true),i*.02);
        check(h.cluster()==34,"Locks the cell straight behind (red audience), ignoring the other hive");
        check(h.isHiveReadyForShot(.24),"Stable UP grants permission");
        check(!h.isHiveReadyForShot(.45),"Getter expires without more update calls");
        h.update(frame(12,true),.46); check(!h.isHiveReadyForShot(.46),"Frozen camera cannot rearm");
        for(int i=13;i<=26;i++) h.update(frame(i,true),.46+(i-12)*.02);
        check(h.isHiveReadyForShot(.74),"Distinct frames recover");
        h.update(frame(27,false),.76); check(!h.isHiveReadyForShot(.76),"One contradiction revokes immediately");
        for(int i=28;i<=40;i++) h.update(frame(i,false),.76+(i-27)*.02);
        check(h.state(1.02)==IsHiveReadyForShot.State.DOWN,"DOWN confirms independently");
        h.update(null,1.04); check(h.state(1.04)==IsHiveReadyForShot.State.UNKNOWN,"Missing frame is UNKNOWN");
        h.update(frame(1,true),1.06); check(!h.isHiveReadyForShot(1.06),"Camera reboot requires reconfirmation");
        h.reset(); check(h.cluster()==34,"Reset keeps which cell is ours");
        // Only the other alliance's UP cell in view: never counts for us.
        for(int i=2;i<30;i++) h.update(new IsHiveReadyForShot.Frame(i,tag(42,49.7,25,40,M),tag(43,49.7,20,40,M)),1.1+i*.02);
        check(!h.isHiveReadyForShot(1.7),"Other hive's UP cell never permits a shot");
        // Our cell half way through a tip, and tags that disagree.
        for(int i=30;i<50;i++) h.update(frame(i,42.6,M),1.7+(i-30)*.02);
        check(!h.isHiveReadyForShot(2.1),"Tipping (between bands) is UNKNOWN");
        for(int i=50;i<70;i++) h.update(new IsHiveReadyForShot.Frame(i,tag(34,49.7,-6.9,40,M),tag(35,35.6,-2.3,40,M)),2.1+(i-50)*.02);
        check(!h.isHiveReadyForShot(2.5),"Tags that disagree are UNKNOWN");
        for(int i=70;i<90;i++) h.update(new IsHiveReadyForShot.Frame(i,tag(36,49.7,2.3,40,M)),2.5+(i-70)*.02);
        check(h.isHiveReadyForShot(2.88),"One of our tags is enough");
        h.update(new IsHiveReadyForShot.Frame(91,new IsHiveReadyForShot.Tag(36,.05,-.5,0)),2.9);
        check(!h.isHiveReadyForShot(2.9),"Impossible pose rejected");
        // Never seen our cell: other hive alone does not get locked as ours.
        h=hive();
        for(int i=1;i<30;i++) h.update(new IsHiveReadyForShot.Frame(i,tag(42,49.7,16,40,M)),i*.02);
        check(h.cluster()<0&&!h.isHiveReadyForShot(.6),"Tags 16 in to the side are not our cell");
        // Secondary: our cell first seen when it comes UP; the flip side of a cell may be in view first.
        h=hive();
        for(int i=1;i<30;i++) h.update(new IsHiveReadyForShot.Frame(i),i*.02);
        check(h.cluster()<0&&!h.isHiveReadyForShot(.6),"No tags: no cell, no shot");
        for(int i=30;i<45;i++) h.update(new IsHiveReadyForShot.Frame(i,tag(30,49.7,-9.6,40,M),tag(31,49.7,-5,40,M)),i*.02);
        check(h.cluster()==30&&h.isHiveReadyForShot(.88),"Secondary locks red scoring cell when it comes UP");
        // Not calibrated: identifies the cell, never shoots.
        h=new IsHiveReadyForShot(M.withTilt(Double.NaN));
        for(int i=1;i<=30;i++) h.update(frame(i,true),i*.02);
        check(h.cluster()==34&&!h.isHiveReadyForShot(.6)&&h.reason.contains("not calibrated"),"Uncalibrated tilt never shoots");
        // Off-center camera: corrected by the sideways number.
        IsHiveReadyForShot.Mount off=new IsHiveReadyForShot.Mount(14,35,-4,49.7,35.6,3,12.5);
        check(IsHiveReadyForShot.nearestCluster(frame(1,49.7,off),off)==34,"Sideways correction keeps our cell");
    }
    /** A frame without our tags (ball in flight, blur) is not evidence; a contradicting frame is. */
    private static void missesVsContradictions() {
        IsHiveReadyForShot.Frame none;
        IsHiveReadyForShot h=new IsHiveReadyForShot(M,34);
        for(int i=1;i<=12;i++) h.update(frame(i,true),i*.02);
        check(h.isHiveReadyForShot(.24),"Stable UP");
        h.update(new IsHiveReadyForShot.Frame(13),.26); check(h.isHiveReadyForShot(.26)&&h.reason.startsWith("Holding UP"),"One missed frame keeps permission: "+h.reason);
        h.update(new IsHiveReadyForShot.Frame(14,tag(42,49.7,25,40,M)),.28); check(h.isHiveReadyForShot(.28),"Only the other hive in view is a miss, not permission from it");
        h.update(frame(15,true),.30); check(h.isHiveReadyForShot(.30),"Sighting after a miss continues");
        for(int i=16;i<=40;i++) { h.update(new IsHiveReadyForShot.Frame(i),.30+(i-15)*.02); if(.30+(i-15)*.02>.50+1e-9) check(!h.isHiveReadyForShot(.30+(i-15)*.02),"Hidden cell loses permission after MISS_HOLD"); }
        check(h.state(.80)==IsHiveReadyForShot.State.UNKNOWN&&h.reason.contains("not in view"),"Long miss is UNKNOWN: "+h.reason);
        // Hold never outlives the last sighting, even if update stops being called.
        h=new IsHiveReadyForShot(M,34);
        for(int i=1;i<=12;i++) h.update(frame(i,true),i*.02);
        h.update(new IsHiveReadyForShot.Frame(13),.40);
        check(h.isHiveReadyForShot(.40)&&!h.isHiveReadyForShot(.4401),"Getter expires MISS_HOLD after the last sighting, not the last empty frame");
        // A contradiction during a hold revokes at once.
        h=new IsHiveReadyForShot(M,34);
        for(int i=1;i<=12;i++) h.update(frame(i,true),i*.02);
        h.update(new IsHiveReadyForShot.Frame(13),.26); h.update(frame(14,42.6,M),.28);
        check(!h.isHiveReadyForShot(.28),"Between-bands frame after a miss revokes");
        h.update(new IsHiveReadyForShot.Frame(15),.30); h.update(frame(16,true),.32);
        check(!h.isHiveReadyForShot(.32),"Re-confirmation needed after a contradiction");
        h=new IsHiveReadyForShot(M,34);
        for(int i=1;i<=12;i++) h.update(frame(i,true),i*.02);
        h.update(new IsHiveReadyForShot.Frame(13),.26); h.update(frame(14,false),.28);
        check(!h.isHiveReadyForShot(.28),"DOWN frame after a miss revokes");
        // Confirmation counts sightings through misses; it still needs CONFIRM_FRAMES and CONFIRM_SECONDS.
        h=new IsHiveReadyForShot(M,34);
        double first=Double.NaN;
        for(int i=1;i<=40;i++) { double t=i*.02; h.update(i%2==0?frame(i,true):new IsHiveReadyForShot.Frame(i),t); if(h.isHiveReadyForShot(t)&&Double.isNaN(first)) first=t; }
        check(Math.abs(first-.20)<1e-9,"Alternate hit/miss: sightings at .04-.16 s; 0.15 s of agreement first holds at .20: "+first);
        h=new IsHiveReadyForShot(M,34);
        for(int i=1;i<=3;i++) h.update(frame(i,true),i*.02);
        for(int i=4;i<=20;i++) h.update(new IsHiveReadyForShot.Frame(i),i*.02);
        h.update(frame(21,true),.42);
        check(!h.isHiveReadyForShot(.42),"Gap longer than MISS_HOLD restarts confirmation");
        // Camera faults still forget at once.
        h=new IsHiveReadyForShot(M,34);
        for(int i=1;i<=12;i++) h.update(frame(i,true),i*.02);
        h.update(null,.26); check(!h.isHiveReadyForShot(.26),"Missing camera result is a fault, not a miss");
        // Side AUTO identification also tolerates misses but not the other cell.
        h=new IsHiveReadyForShot(M,IsHiveReadyForShot.allowedCells(false,0));
        for(int i=1;i<=8;i++) h.update(i%2==0?frame(i,true):new IsHiveReadyForShot.Frame(i),i*.02);
        check(h.cluster()==34,"Identification survives interleaved misses");
        h=new IsHiveReadyForShot(M,IsHiveReadyForShot.allowedCells(false,0));
        for(int i=1;i<=3;i++) h.update(frame(i,true),i*.02);
        h.update(new IsHiveReadyForShot.Frame(4,tag(42,49.7,1,40,M)),.08);
        h.update(frame(5,true),.10);
        check(h.cluster()<0,"Another allowed cell in between restarts identification");
    }
    private static void autonomousTagGate() {
        PollenHiveSettings.Values camera = new PollenHiveSettings.Values(PollenHiveSettings.CAMERA, false);
        camera.set("extraHighIn", 0);
        camera.set("forgivenFrames", 0);
        IsHiveReadyForShot.Mount exact = IsHiveReadyForShot.Mount.from(camera);
        IsHiveReadyForShot strict = new IsHiveReadyForShot(exact, 38);
        for (int i = 1; i <= 24; i++) {
            double height = i <= 12 ? exact.upIn + exact.bandIn + 1 : exact.upIn;
            strict.updateForAutonomous(new IsHiveReadyForShot.Frame(i, tag(38, height, 0, 60, exact)), i*.02);
            if (i == 12) check(!strict.isHiveReadyForShot(.24), "No extra height after INIT edit");
        }
        check(strict.isHiveReadyForShot(.48), "Measured UP still qualifies");
        strict.updateForAutonomous(new IsHiveReadyForShot.Frame(25, tag(38, exact.downIn, 0, 60, exact)), .5);
        check(!strict.isHiveReadyForShot(.5), "Zero outliers means immediate revocation");

        // M: UP 49.7 +/- 3, so the autonomous UP window is 46.7 to 55.7 in.
        IsHiveReadyForShot h=new IsHiveReadyForShot(M,38);
        for(int i=1;i<=12;i++) {
            h.updateForAutonomous(new IsHiveReadyForShot.Frame(i,tag(38,51.5,14,60,M),tag(39,52,0,60,M),
                    tag(41,60+i*.3,10,60,M)),i*.02);
        }
        check(h.isHiveReadyForShot(.24),"Median ignores one outlier tag; a sideways tag still counts");

        h=new IsHiveReadyForShot(M,38);
        for(int i=1;i<=12;i++) h.updateForAutonomous(new IsHiveReadyForShot.Frame(i,tag(41,54.1+(i%2)*.4,14,60,M)),i*.02);
        check(h.isHiveReadyForShot(.24),"A high UP reading (54-55 in, seen on the field) qualifies");
        h.updateForAutonomous(new IsHiveReadyForShot.Frame(13,tag(41,58,14,60,M)),.26);
        h.updateForAutonomous(new IsHiveReadyForShot.Frame(14,tag(41,40,14,60,M)),.28);
        check(h.isHiveReadyForShot(.28),"Two out-of-window frames in a row do not revoke permission");
        h.updateForAutonomous(new IsHiveReadyForShot.Frame(15,tag(41,54.1,14,60,M)),.30);
        check(h.isHiveReadyForShot(.30),"An in-window frame after forgiven frames keeps permission");
        for(int i=16;i<=18;i++) h.updateForAutonomous(new IsHiveReadyForShot.Frame(i,tag(41,42,14,60,M)),i*.02);
        check(!h.isHiveReadyForShot(.36),"Three out-of-window frames in a row revoke permission");

        // v47 hole: a steady tag at a DOWN or tipping height must never arm.
        for(double low:new double[]{30.5,35.6,39.3,44}) {
            h=new IsHiveReadyForShot(M,38);
            for(int i=1;i<=100;i++) {
                h.updateForAutonomous(new IsHiveReadyForShot.Frame(i,tag(38,low,0,60,M),tag(39,low+.2,0,60,M)),i*.02);
                check(!h.isHiveReadyForShot(i*.02),"A steady DOWN/tipping cell never qualifies: "+low);
            }
        }
        // Mostly DOWN with an occasional UP-looking frame never confirms.
        h=new IsHiveReadyForShot(M,38);
        for(int i=1;i<=60;i++) {
            h.updateForAutonomous(new IsHiveReadyForShot.Frame(i,tag(38,i%4==0?52:40,0,60,M)),i*.02);
            check(!h.isHiveReadyForShot(i*.02),"Three DOWN frames out of four never confirm UP");
        }
        h=new IsHiveReadyForShot(M,38);
        for(int i=1;i<=70;i++) {
            double now=i*.02;
            h.updateForAutonomous(new IsHiveReadyForShot.Frame(i,tag(41,60,10,60,M),tag(42,49.7,0,60,M)),now);
            check(!h.isHiveReadyForShot(now),"An in-band wrong-cell tag cannot arm");
        }

        PollenHiveRoute c=new PollenHiveRoute(PollenHiveRoute.Plan.SECONDARY);
        h=new IsHiveReadyForShot(M,38);
        PollenHiveAuto a=new PollenHiveAuto(c,h,PollenHiveAuto.Run.SHOT_ONLY); a.start(0);
        PollenHiveAuto.Output o=null;
        for(int i=1;i<=100;i++) {
            o=a.tick(i*.02,new IsHiveReadyForShot.Frame(i,tag(41,54.1,14,60,M)),0,0,0,SLOW,true);
            check(!o.feed&&o.intake==0,"Wait for the launcher without feeding");
        }
        check(o.decision.contains("hive_up_latched=true"),"High UP tag completes auto confirmation");
        o=a.tick(2.02,new IsHiveReadyForShot.Frame(101,tag(41,58,14,60,M)),0,0,0,SLOW,true);
        check(o.decision.contains("hive_up_latched=true"),"One odd frame during spin-up keeps the latch");
        o=a.tick(2.04,new IsHiveReadyForShot.Frame(102,tag(41,40,14,60,M)),0,0,0,SLOW,true);
        o=a.tick(2.06,new IsHiveReadyForShot.Frame(103,tag(41,40,14,60,M)),0,0,0,SLOW,true);
        o=a.tick(2.08,new IsHiveReadyForShot.Frame(104,tag(41,40,14,60,M)),0,0,0,1180,true);
        check(!o.feed,"A latch earned during spin-up cannot start feeding after permission is lost");
        for(int i=105;i<=200;i++) {
            o=a.tick(i*.02,new IsHiveReadyForShot.Frame(i,tag(41,54.1,14,60,M)),0,0,0,1180,true);
            if(o.feed) break;
        }
        check(o.feed&&o.intake==1,"A re-confirmed UP cell starts the volley at full intake");
    }

    private static PollenHiveCalibration capture(boolean tilt, IsHiveReadyForShot.Mount mount,
            IsHiveReadyForShot.State expected, double actualHeight) {
        PollenHiveCalibration c=new PollenHiveCalibration(tilt,mount,expected,34);
        for(int i=1;i<=60;i++) c.add(frame(i,actualHeight,M),i*.05);
        return c;
    }
    private static void calibration() {
        IsHiveReadyForShot.Mount unset=M.withTilt(Double.NaN);
        PollenHiveCalibration c=capture(true,unset,IsHiveReadyForShot.State.UP,49.7);
        check(c.problem().isEmpty()&&Math.abs(c.tiltDeg()-35)<1e-8,"Known tilt recovered: "+c.problem());
        check(c.frames==60&&c.candidateMount().tiltUpDeg==35,"Accepted independent frames and rounded preview");
        c.add(frame(60,true),3.1); check(c.frames==60,"Repeated result not counted");
        c=new PollenHiveCalibration(true,unset,IsHiveReadyForShot.State.UP,34);
        for(int i=1;i<60;i++) c.add(new IsHiveReadyForShot.Frame(i,new IsHiveReadyForShot.Tag(34,0,0,.1)),i*.05);
        c.add(frame(60,true),3);
        check(c.frames==1&&c.rejected==59&&!c.problem().isEmpty(),"59 impossible solves + one good frame rejected");
        c=new PollenHiveCalibration(true,unset,IsHiveReadyForShot.State.UP,34);
        for(int i=1;i<=60;i++) c.add(frame(i,true),i*.001);
        check(!c.problem().isEmpty(),"Burst under minimum observation span rejected");
        c=new PollenHiveCalibration(true,unset,IsHiveReadyForShot.State.UP,34);
        for(int i=1;i<=60;i++) c.add(frame(i,49.7+(i%2==0?4:-4),M),i*.05);
        check(c.problem().contains("noisy"),"Moving hive rejected");
        check(capture(false,M,IsHiveReadyForShot.State.UP,49.7).problem().isEmpty(),"Physical UP verified with production detector");
        check(capture(false,M,IsHiveReadyForShot.State.DOWN,35.6).problem().isEmpty(),"Physical DOWN verified by the calibration detector");
        check(!capture(false,M,IsHiveReadyForShot.State.DOWN,49.7).problem().isEmpty(),"Incorrect physical label cannot pass");
        c=new PollenHiveCalibration(false,M,IsHiveReadyForShot.State.DOWN,34);
        for(int i=1;i<=60;i++) c.add(new IsHiveReadyForShot.Frame(i,tag(34,30,-2,40,M),tag(35,41.2,2,40,M)),i*.05);
        check(!c.problem().isEmpty(),"Disagreeing tags cannot cancel into a passing mean");
        PollenHiveCalibration wrongTilt=capture(true,unset,IsHiveReadyForShot.State.UP,35.6);
        check(wrongTilt.problem().isEmpty(),"Wrong physical input can produce mathematically valid tilt");
        c=capture(false,wrongTilt.candidateMount(),IsHiveReadyForShot.State.DOWN,35.6);
        check(c.falseUp>0&&!c.problem().isEmpty(),"Independent DOWN check exposes mistaken DOWN-as-UP tilt capture");
        c=new PollenHiveCalibration(false,M,IsHiveReadyForShot.State.DOWN,34);
        for(int i=1;i<=60;i++) c.add(new IsHiveReadyForShot.Frame(i),i*.05);
        check(c.blockedOnly()&&c.problem().isEmpty()&&c.report()[1].startsWith("BLOCKED ONLY"),"Fresh hidden DOWN is blocking evidence, not detected DOWN");
        for(int i=61;i<=80;i++) c.add(new IsHiveReadyForShot.Frame(60),i*.05);
        check(!c.problem().isEmpty(),"Frozen stream after enough empty DOWN frames cannot pass");
        PollenHiveCalibration missing=new PollenHiveCalibration(false,M,IsHiveReadyForShot.State.DOWN,34);
        for(int i=1;i<=60;i++) missing.add(null,i*.05);
        check(!missing.problem().isEmpty(),"Disconnected camera cannot pass hidden-DOWN check");
        PollenHiveCalibrationSession session=new PollenHiveCalibrationSession(unset);
        session.beginTilt(); session.accept(capture(true,unset,IsHiveReadyForShot.State.UP,49.7));
        check(session.candidate&&!session.canSave(),"Tilt alone not validated");
        session.accept(capture(false,session.live,IsHiveReadyForShot.State.UP,49.7));
        check(!session.canSave(),"UP alone not validated");
        session.accept(capture(false,session.live,IsHiveReadyForShot.State.DOWN,35.6));
        check(session.canSave(),"Both physical labels enable saving");
        session.accept(capture(false,session.live,IsHiveReadyForShot.State.DOWN,49.7));
        check(!session.canSave(),"Failed repeat revokes previous pass");
        session.beginTilt();
        check(!session.candidate&&!session.canSave()&&Double.isNaN(session.live.tiltUpDeg),"New capture discards old candidate and validations");
        session.accept(missing);
        check(!session.canSave(),"Rejected capture cannot revive candidate");
        IsHiveReadyForShot h=hive();
        for(int i=1;i<=3;i++) h.update(frame(i,true),i*.02);
        h.update(null,.08); h.update(frame(4,true),.1);
        check(h.cluster()<0,"Identification must restart after missing frame");
        for(int i=5;i<=7;i++) h.update(frame(i,true),.1+(i-4)*.02);
        check(h.cluster()==34,"Four new consecutive frames lock cell");
        h.reset(); check(h.cluster()==34,"Established cell lock survives reset");
    }
    private static void sides() {
        check(Arrays.equals(IsHiveReadyForShot.allowedCells(false,0),new int[]{34,42})&&Arrays.equals(IsHiveReadyForShot.allowedCells(true,0),new int[]{30,38})
            &&Arrays.equals(IsHiveReadyForShot.allowedCells(false,1),new int[]{34})&&Arrays.equals(IsHiveReadyForShot.allowedCells(true,2),new int[]{38}),
            "Primary = 34 red / 42 blue, secondary = 30 red / 38 blue");
        // AUTO primary: a centered secondary-side cell (30) is not a candidate; ours (34) is.
        IsHiveReadyForShot h=new IsHiveReadyForShot(M,IsHiveReadyForShot.allowedCells(false,0));
        for(int i=1;i<20;i++) h.update(new IsHiveReadyForShot.Frame(i,tag(30,49.7,0,40,M)),i*.02);
        check(h.cluster()<0&&!h.isHiveReadyForShot(.4),"AUTO primary ignores secondary-side cells");
        for(int i=20;i<40;i++) h.update(frame(i,true),i*.02);
        check(h.cluster()==34&&h.isHiveReadyForShot(.78),"AUTO primary finds red 34-37");
        // Forced BLUE primary: cell 42 from the start, red tags straight behind never count.
        h=new IsHiveReadyForShot(M,IsHiveReadyForShot.allowedCells(false,2));
        check(h.cluster()==42,"Forced side fixes the cell before any frame");
        for(int i=1;i<20;i++) h.update(frame(i,true),i*.02);
        check(!h.isHiveReadyForShot(.38)&&h.lastTagCount==0,"Forced BLUE on a red start: red tags ignored, far blue tag (25 in aside) ignored");
        for(int i=20;i<40;i++) h.update(new IsHiveReadyForShot.Frame(i,tag(42,49.7,-3,40,M),tag(43,49.7,2,40,M)),i*.02);
        check(h.isHiveReadyForShot(.78),"Forced BLUE: blue cell UP shoots");
        PollenHiveRoute r=new PollenHiveRoute(PollenHiveRoute.Plan.PRIMARY); check(r.side()==0,"Side default is AUTO");
    }
    private static void settings() {
        PollenHiveSettings.Values cam=new PollenHiveSettings.Values(PollenHiveSettings.CAMERA,false);
        check(cam.changedCount()==0&&cam.overrides().isEmpty()&&Double.isFinite(cam.get("tilt")),"Camera starts at defaults (promoted robot calibration)");
        int tilt=cam.index("tilt"); double tiltDefault=cam.def(tilt);
        cam.v[tilt]=Double.NaN; cam.edit(tilt,1); check(cam.v[tilt]==40&&cam.changed(tilt)&&cam.unsaved(tilt),"First press on NOT SET tilt gives 40");
        cam.edit(tilt,1); cam.edit(tilt,1); check(cam.v[tilt]==40.2,"Steps without float noise: "+cam.v[tilt]);
        check(cam.line(tilt).contains("CHANGED (default "+PollenHiveSettings.format("tilt",tiltDefault)+")")&&cam.line(tilt).contains("NOT SAVED"),"Line shows change: "+cam.line(tilt));
        cam.markSaved(); check(!cam.unsaved(tilt)&&!cam.line(tilt).contains("NOT SAVED"),"Saved edit no longer NOT SAVED");
        check(cam.overrides().size()==1&&cam.overrides().getProperty("tilt").equals("40.2"),"Only the change is saved");
        PollenHiveSettings.Values back=new PollenHiveSettings.Values(PollenHiveSettings.CAMERA,false);
        check(back.load(cam.overrides()).isEmpty()&&back.get("tilt")==40.2&&back.changedCount()==1&&back.unsavedCount()==0,"Saved change reloads");
        Properties bad=new Properties(); bad.setProperty("nonsense","3"); bad.setProperty("band","99"); bad.setProperty("lensHeight","abc");
        back=new PollenHiveSettings.Values(PollenHiveSettings.CAMERA,false);
        check(back.load(bad).split(", ").length==3&&back.changedCount()==0,"Unknown, out-of-range and bad values ignored and reported");
        PollenHiveRoute r=new PollenHiveRoute(PollenHiveRoute.Plan.SECONDARY);
        check(r.values.get("launcher") == 1060, "Secondary launch speed");
        r.values.set("launcher", 1200);
        Properties o = r.values.overrides();
        check(o.size()==1&&o.getProperty("launcher").equals("1200.0"),"Execution is never saved");
        Properties nan=new Properties(); nan.setProperty("lensHeight","NaN");
        check(cam.load(nan).contains("lensHeight")&&Double.isFinite(cam.get("lensHeight")),"Only tilt may load NaN");
        r.values.resetAll();
        java.util.Properties stale = new java.util.Properties();
        stale.setProperty("execution", "0");
        stale.setProperty("collection.intake", ".5");
        r.values.load(stale);
        check(r.values.changedCount()==0 && r.values.overrides().isEmpty()
                && r.toString().startsWith("execution=2.0, ") && r.collectionSettings().get("rollerPower")==1,
                "Retired settings cannot change LIVE or activate stale roller power");
        for(PollenHiveSettings.Row[] rows:new PollenHiveSettings.Row[][]{PollenHiveSettings.ROUTE,PollenHiveSettings.CAMERA})
            for(PollenHiveSettings.Row row:rows) for(double d:new double[]{row.primary,row.secondary})
                check(Double.isNaN(d)||(d>=row.min&&d<=row.max),"Default inside its range: "+row.key);
    }
    private static void squaresUpInPlace() {
        PollenHiveRoute.Node[] leg={PollenHiveRoute.Node.move("POINT",10,0,0,.6)};
        for(double threshold:new double[]{.12,.17}) {
            PollenHiveMotion m=new PollenHiveMotion(leg);
            double hd=Math.toRadians(-2.3), first=Double.NaN; PollenHiveMotion.Output o=null; int i;
            for(i=1;i<=200;i++) {
                o=m.tick(i*.02,10-.3,.3,hd);
                check(o.fault==null,"Squaring never faults: "+o.fault);
                if(o.done) break;
                if(Double.isNaN(first)&&o.turn!=0) first=Math.abs(o.turn);
                if(Math.abs(o.turn)>=threshold) hd-=o.turn*3*.02; // clockwise for +turn
            }
            check(first>=PollenOdometryDrive.MIN_TURN_POWER,"In-place squaring starts with a real turn: "+first);
            check(o.done&&Math.abs(Math.toDegrees(hd))<=2&&i*.02<2.5,
                    "A crooked in-position stop squares up and moves on (stiction "+threshold+"): "+Math.toDegrees(hd)+" deg at "+i*.02+" s");
        }
        PollenHiveMotion m=new PollenHiveMotion(leg);
        PollenHiveMotion.Output o=null; int i;
        for(i=1;i<=400;i++) { o=m.tick(i*.02,10-.3,.3,Math.toRadians(-2.3)); if(o.done||o.fault!=null) break; }
        check(o.done&&o.fault==null&&i*.02<=3.2,"A robot that cannot turn keeps going after "+PollenHiveMotion.SQUARE_GIVE_UP_S+" s, never hangs");
    }
    private static void primaryFirstVolleyAlways() {
        for(int variant=0;variant<2;variant++) {
            boolean slowLauncher=variant==0;
            PollenHiveRoute c=new PollenHiveRoute(PollenHiveRoute.Plan.PRIMARY);
            PollenHiveAuto a=new PollenHiveAuto(c,hive()); a.start(0);
            PollenOdometryTest.SimRobot robot=new PollenOdometryTest.SimRobot();
            robot.leftLimit=PollenFieldGeometry.END_WALL_INCHES-9+PollenFieldGeometry.PRIMARY_START_X_INCHES;
            boolean firstFeed=false; double feedAt=Double.NaN; PollenHiveAuto.Output o=null;
            for(int i=1;i<=1501&&!firstFeed;i++) {
                double t=i*.02;
                // Slow launcher: it reads SLOW ticks/s, below 96 % of the target, the whole run.
                o=a.tick(t,frame(i,true),robot.x,robot.y,robot.h,slowLauncher?SLOW:(o==null?0:o.launcher),true);
                if(o.finished) break;
                if(o.phase.equals("FIRST")&&o.feed) { firstFeed=true; feedAt=t; }
                // Blocked: the robot cannot move at all, so the drive to the spot fails.
                if(slowLauncher) robot.step(o.forward,o.strafe,o.turn,false,.02);
            }
            check(firstFeed&&feedAt<20,(slowLauncher?"Slow launcher":"Blocked drive")+": primary first volley still fires at "+feedAt+": "+(o==null?"":o.reason));
        }
    }
    /** v53: the angled primary's FIRST stop 0.56 in off the spot (field, 2026-11-21) still shoots. */
    private static void angledPrimaryFirstOff() {
        PollenHiveRoute c=new PollenHiveRoute(PollenHiveRoute.Plan.PRIMARY);
        PollenHiveAuto a=new PollenHiveAuto(c,hive()); a.start(0);
        PollenOdometryTest.SimRobot robot=new PollenOdometryTest.SimRobot();
        robot.leftLimit=PollenFieldGeometry.END_WALL_INCHES-9+PollenFieldGeometry.PRIMARY_START_X_INCHES;
        boolean shifted=false,firstFeed=false; PollenHiveAuto.Output o=null;
        for(int i=1;i<=400;i++) {
            o=a.tick(i*.02,frame(i,true),robot.x,robot.y,robot.h,o==null?0:o.launcher,true);
            if(!shifted&&o.phase.equals("SETTLE")) { robot.x-=.56; robot.vf=0; shifted=true; }
            if(o.phase.equals("FIRST")&&o.feed) firstFeed=true;
            robot.step(o.forward,o.strafe,o.turn,false,.02);
            if(firstFeed) break;
        }
        check(shifted&&firstFeed,"Angled primary first volley fires 0.56 in off the spot: "+o.phase+" "+o.reason);
    }
    /** v53: an angled secondary stopped 0.8 in off its spot still waits for UP, then shoots. */
    private static void angledSecondaryFirstOff() {
        PollenHiveRoute c=new PollenHiveRoute(PollenHiveRoute.Plan.SECONDARY); c.beginMatchSetup(); c.selectMatchAlliance(true);
        PollenHiveAuto a=new PollenHiveAuto(c,new IsHiveReadyForShot(M,38)); a.start(0);
        PollenOdometryTest.SimRobot robot=new PollenOdometryTest.SimRobot();
        boolean shifted=false,earlyFeed=false,firstFeed=false; PollenHiveAuto.Output o=null;
        for(int i=1;i<=600;i++) {
            double t=i*.02;
            IsHiveReadyForShot.Frame f=t>=6?new IsHiveReadyForShot.Frame(i,tag(41,52,10,60,M)):new IsHiveReadyForShot.Frame(i);
            o=a.tick(t,f,robot.x,robot.y,robot.h,o==null?0:o.launcher,true);
            if(!shifted&&o.phase.equals("SETTLE")) { robot.x-=.8; robot.vf=0; shifted=true; }
            if(o.feed&&t<6) earlyFeed=true;
            if(o.phase.equals("FIRST")&&o.feed) firstFeed=true;
            robot.step(o.forward,o.strafe,o.turn,false,.02);
            if(firstFeed) break;
        }
        check(shifted&&!earlyFeed&&firstFeed,"Angled secondary 0.8 in off waits for UP, then shoots: "+o.phase+" "+o.reason);
    }
    /** v52: the alliance an auto saves for TeleOp, and Circle aiming only at that alliance. */
    private static void allianceForTeleOp() {
        java.util.Properties p=PollenAlliance.toProperties(PollenAlliance.BLUE,1000,"PollenHivePrimaryAngledAuto");
        PollenAlliance.Saved s=PollenAlliance.parse(p);
        check(s!=null&&s.side==PollenAlliance.BLUE&&s.wallMs==1000&&s.source.equals("PollenHivePrimaryAngledAuto"),"Alliance round trip");
        check(s.describe(1000+12*60000).equals("BLUE, from PollenHivePrimaryAngledAuto 12 min ago"),"Alliance age: "+s.describe(1000+12*60000));
        check(PollenAlliance.parse(new java.util.Properties())==null,"No file content = no alliance");
        java.util.Properties bad=new java.util.Properties(); bad.setProperty("alliance","GREEN");
        check(PollenAlliance.parse(bad)==null,"Unknown alliance is ignored");
        boolean rejected=false; try { PollenAlliance.toProperties(0,1,"x"); } catch(IllegalArgumentException ex) { rejected=true; }
        check(rejected,"AUTO (detect) is never saved");
        check(java.util.Arrays.equals(PollenAlliance.cells(1),new int[]{30,34})&&java.util.Arrays.equals(PollenAlliance.cells(2),new int[]{38,42})
                &&PollenAlliance.cells(0).length==4,"Alliance cells");
        // A red cell straight ahead, a blue cell 30 in to the side.
        IsHiveReadyForShot.Frame f=new IsHiveReadyForShot.Frame(1,tag(34,49.7,0,60,M),tag(35,49.7,4,60,M),
                tag(42,49.7,30,60,M),tag(43,49.7,34,60,M));
        check(PollenHiveAim.bearing(f,M,0).cluster==34,"Any alliance: nearest cell");
        check(PollenHiveAim.bearing(f,M,0,PollenAlliance.cells(PollenAlliance.BLUE)).cluster==42,"Blue: aims at the blue cell even if red is nearer");
        check(PollenHiveAim.bearing(new IsHiveReadyForShot.Frame(2,tag(34,49.7,0,60,M)),M,0,PollenAlliance.cells(PollenAlliance.BLUE))==null,
                "Blue with only red tags in view: no aim");
        PollenHiveAim aim=new PollenHiveAim(); aim.setCells(PollenAlliance.cells(PollenAlliance.BLUE));
        String e=aim.start(0,PollenHiveAim.Source.CAMERA,0,Double.NaN,Double.NaN,false,new IsHiveReadyForShot.Frame(3,tag(34,49.7,0,60,M)),0,M);
        check(e.startsWith("AIM_REFUSED")&&aim.lastResult().contains("alliance"),"Circle refuses when only the other alliance is in view: "+aim.lastResult());
    }
    /** v41: Beta Secondary Shooter - Angled. Drive to the spot, turn, wait for UP, shoot, flower,
     * back to the spot, shoot again with no camera wait, park straight from the spot. */
    private static void angledSecondary(boolean upAfterReturn) {
        PollenHiveRoute c=new PollenHiveRoute(PollenHiveRoute.Plan.SECONDARY);
        check(c.values.get("shotLeftIn")==-10.5&&c.values.get("shotAwayIn")==8,"Secondary angled spot: 10.5 in right, 8 in away");
        c.validate(true);
        double aim=Math.toRadians(PollenFieldGeometry.aimDegrees(8,-10.5,PollenConfig.AIM_TARGET_LEFT_IN,PollenFieldGeometry.cellLeftOfStartInches(true)));
        check(Math.abs(c.shotHeading()-aim)<1e-12&&Math.toDegrees(aim)>8&&Math.toDegrees(aim)<12,
                "v43: secondary angled turns the launcher about 10 deg left toward the cell: "+Math.toDegrees(aim));
        check(c.collectionOutbound()[0].name.equals("ALIGN WITH FLOWER")&&c.collectionPark().length==1
                &&c.collectionPark()[0].name.equals("PARK"),"One leg to the flower; park straight from the spot");
        PollenHiveRoute bad=new PollenHiveRoute(PollenHiveRoute.Plan.SECONDARY);
        bad.values.v[bad.values.index("shotLeftIn")]=2; // toward the midline: the robot would cross it
        boolean rejected=false; try { bad.validate(true); } catch(IllegalArgumentException ex) { rejected=true; }
        check(rejected,"A secondary spot across the alliance midline fails INIT");
        int[] order=c.menuOrder(PollenHiveAuto.Run.MATCH);
        List<String> keys = new ArrayList<>();
        for (int i : order) keys.add(c.values.rows[i].key);
        check(keys.containsAll(Arrays.asList("shotLeftIn", "shotAwayIn", "aimTargetLeftIn"))
                && keys.get(0).equals("side") && !keys.contains("execution")
                && keys.contains("collection.rollerPower"), "Match menu");
        c.values.set("collection.rollerPower", .65);
        boolean sawDwell = false;
        PollenHiveAuto a=new PollenHiveAuto(c,new IsHiveReadyForShot(M,38)); a.start(0);
        PollenOdometryTest.SimRobot robot=new PollenOdometryTest.SimRobot();
        java.util.List<String> phases=new java.util.ArrayList<>();
        boolean firstFeed=false,secondFeed=false,spunUp=false,drained=false,returning=false;
        double shotX=8,shotY=-10.5;
        PollenHiveAuto.Output o=null;
        for(int i=1;i<=1501;i++) {
            double t=i*.02;
            boolean up=phases.contains("RETURN")?upAfterReturn:t>=4;
            IsHiveReadyForShot.Frame frame=up?new IsHiveReadyForShot.Frame(i,tag(41,54.1,10,60,M))
                    :new IsHiveReadyForShot.Frame(i);
            o=a.tick(t,frame,robot.x,robot.y,robot.h,o==null?0:o.launcher,true);
            String phase=o.phase.split(":")[0];
            if(phases.isEmpty()||!phases.get(phases.size()-1).equals(phase)) phases.add(phase);
            boolean moving=o.forward!=0||o.strafe!=0||o.turn!=0;
            if(phase.equals("TO_SHOT")||phase.equals("RETURN")||phase.equals("ALIGN_SHOT"))
                check(o.launcher==1060&&!o.drainerDown&&(o.intake==0||phase.equals("RETURN")&&o.agitator==0),
                        "Angled secondary pre-spins with scoop up, and only finishes its pickup on the way back");
            if(phase.equals("TO_SHOT")&&moving) spunUp=true;
            if(phase.equals("RETURN")&&moving) returning=true;
            if(o.phase.startsWith("FLOWER")&&o.drainerDown) {
                drained=true;
                check(o.intake==.65, "Flower uses the selected roller power");
            }
            if(phase.equals("RETURN") && o.intake>0) {
                check(o.intake==.65, "Final dwell keeps the flower roller power");
                sawDwell=true;
            }
            if(phase.equals("FIRST")&&t<4) check(!o.feed,"First volley waits for our cell UP");
            if(o.feed&&!o.phase.startsWith("OUTBOUND")&&!o.phase.startsWith("FLOWER")&&!phase.equals("PARK_WAIT")) {
                check(Math.hypot(robot.x-shotX,robot.y-shotY)<=.5&&Math.abs(PollenOdometryDrive.wrap(robot.h-aim))<=Math.toRadians(2),
                        "Secondary angled volleys only at the spot and aimed: "+robot.x+","+robot.y+","+Math.toDegrees(robot.h)+" at "+t);
                if(phase.equals("FIRST")) firstFeed=true;
                if(phase.equals("SECOND")) secondFeed=true;
            }
            robot.step(o.forward,o.strafe,o.turn,false,.02);
            if(phase.equals("FLOWER")&&robot.x<5.1) { robot.x=5.1; robot.vf=0; }
            if(o.finished) break;
        }
        check(spunUp&&phases.indexOf("TO_SHOT")==0&&phases.indexOf("FIRST")>phases.indexOf("ALIGN_SHOT"),"Drive, turn, then wait and shoot: "+phases);
        check(firstFeed&&drained&&sawDwell&&returning&&secondFeed&&o.reason.equals("Finished departure"),
                "Secondary angled shoots, drains, shoots again (camera UP="+upAfterReturn+") and parks: "+phases+" "+o.reason);
    }
    /** A failed first aim must not send a still-loaded secondary to the flower. */
    private static void angledSecondaryMissesPreload(boolean failTurn) {
        PollenHiveRoute c = new PollenHiveRoute(PollenHiveRoute.Plan.SECONDARY);
        // v73: the default aim is turned to on the drive. A bigger one still turns at the spot.
        if (failTurn) c.values.v[c.values.index("aimTargetLeftIn")] = 4;
        c.beginMatchSetup();
        c.selectMatchAlliance(false);
        IsHiveReadyForShot detector = new IsHiveReadyForShot(M, IsHiveReadyForShot.allowedCells(true, c.side()));
        PollenHiveAuto auto = new PollenHiveAuto(c, detector);
        auto.start(0);
        PollenOdometryTest.SimRobot robot = new PollenOdometryTest.SimRobot();
        boolean injected = false, collected = false, fed = false, parked = false;
        PollenHiveAuto.Output o = null;
        for (int i = 1; i <= 1500; i++) {
            // The red secondary cell's tags stay hidden while we simulate the failed aim.
            IsHiveReadyForShot.Frame hidden = new IsHiveReadyForShot.Frame(i);
            o = auto.tick(i * .02, hidden, robot.x, robot.y, robot.h, 1180, true);
            collected |= o.phase.startsWith("OUTBOUND") || o.drainerDown;
            fed |= o.feed || o.agitator != 0;
            parked |= o.phase.startsWith("PARK:");
            if (o.finished) break;
            robot.cannotTurnInPlace = failTurn && o.phase.equals("ALIGN_SHOT") && !collected;
            robot.step(o.forward, o.strafe, o.turn, false, .02);
            if (robot.cannotTurnInPlace) injected = true;
            if (!failTurn && !injected && o.phase.equals("SETTLE")) {
                robot.x += .8;  // just outside shot tolerance, no longer settling at the spot
                injected = true;
            }
            if (o.phase.startsWith("FLOWER") && robot.x < 5.1) { robot.x = 5.1; robot.vf = 0; }
        }
        check(injected && !collected && !fed && parked && o.reason.equals("Finished departure"),
                "Skipped secondary preload must park with four balls: failTurn=" + failTurn
                + " collected=" + collected + " fed=" + fed + " parked=" + parked + " " + o.reason);
    }
    private static void cameraHeightFromFieldTrace() {
        PollenHiveSettings.Values defaults=new PollenHiveSettings.Values(PollenHiveSettings.CAMERA,false);
        IsHiveReadyForShot.Mount mount=IsHiveReadyForShot.Mount.from(defaults);
        IsHiveReadyForShot h=new IsHiveReadyForShot(mount,34);
        for(int i=1;i<=30;i++) h.update(new IsHiveReadyForShot.Frame(i,
                tag(34,52.73,-3,60,mount),tag(35,52.73,0,60,mount),
                tag(36,52.24,3,60,mount),tag(37,53.14,6,60,mount)),i*.02);
        check(h.isHiveReadyForShot(.6),"The measured primary return heights fit the revised UP center");
        for(int i=31;i<=60;i++) h.update(new IsHiveReadyForShot.Frame(i,tag(34,35.6,0,60,mount)),i*.02);
        check(h.state(1.2)==IsHiveReadyForShot.State.DOWN&&!h.isHiveReadyForShot(1.2),"DOWN remains distinct with the new UP center");
    }
    private static void practice() {
        for(boolean secondary:new boolean[]{false,true}) {
            PollenHiveRoute c=new PollenHiveRoute(secondary ? PollenHiveRoute.Plan.SECONDARY : PollenHiveRoute.Plan.PRIMARY);
            PollenHiveAuto a=new PollenHiveAuto(c,hive(),PollenHiveAuto.Run.SHOT_ONLY); a.start(0);
            PollenHiveAuto.Output o=null; boolean fed=false;
            for(int i=1;i<=1351;i++) {
                double t=i*.02;
                double velocity=secondary||t>=.8?1180:SLOW;
                o=a.tick(t,secondary&&t>1?frame(i,true):null,0,0,0,velocity,true);
                check(o.forward==0&&o.strafe==0&&o.turn==0,"Shot-only never drives");
                check(!o.phase.startsWith("PARK")&&!o.phase.startsWith("FLOWER"),"Shot-only never enters route");
                if(secondary&&t<=1) check(!o.feed,"Secondary shot-only waits for physical UP");
                if(!secondary&&t<.8) check(!o.feed,"Primary shot-only still waits for measured launcher speed");
                if(!secondary&&i==40) check(o.feed,"Primary shot-only starts as soon as speed is ready without camera");
                fed|=o.feed; if(o.finished) break;
            }
            check(fed&&o.finished&&o.reason.equals("Stationary shot complete"),"Stationary volley completes without departure");
        }
    }

    private static void matchPlans() {
        for (String mode : PollenRoutePlan.MODES) {
            PollenHiveRoute c = PollenRoutePlan.route(mode);
            for (boolean blue : new boolean[]{true, false}) {
                c.beginMatchSetup();
                check(c.needsMatchAlliance(), "Fresh alliance");
                c.selectMatchAlliance(blue);
                check(c.side() == (blue ? 2 : 1), "Driver choice");
                c.validateForStart(true);
            }
            PollenRoutePlan.Run full = PollenRoutePlan.simulate(c, 0, Double.POSITIVE_INFINITY, null, 10, 5.1);
            check(full.parked && full.secondFeed > 2.95, mode + " completes both volleys");
            PollenRoutePlan.Run blind = PollenRoutePlan.simulate(c, 50, 60, null, 10, 5.1);
            check(blind.parked && Double.isNaN(blind.second), "No camera permission, still park");
            check(Double.isNaN(blind.first) == c.secondary, "Only primary opens without camera");
            if (c.secondary) check(Double.isNaN(blind.pickup), "Keep uncertain load, skip collection");
            c.values.set("matchFlowerCleanup", 0);
            PollenRoutePlan.Run skip = PollenRoutePlan.oneTip(c, 0);
            check(skip.parked && Double.isNaN(skip.pickup), "INIT disables pickup without disabling park");
        }
    }

    public static void main(String[] args) {
        classifier(); missesVsContradictions(); autonomousTagGate(); calibration(); sides(); settings();
        squaresUpInPlace(); primaryFirstVolleyAlways(); angledPrimaryFirstOff(); angledSecondaryFirstOff();
        allianceForTeleOp(); angledSecondary(true); angledSecondary(false);
        angledSecondaryMissesPreload(false); angledSecondaryMissesPreload(true);
        cameraHeightFromFieldTrace(); practice(); matchPlans();
        System.out.println("Hive checks passed: " + checks);
    }
}
