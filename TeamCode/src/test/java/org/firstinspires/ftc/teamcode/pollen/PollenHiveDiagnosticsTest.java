package org.firstinspires.ftc.teamcode.pollen;

import java.io.*;
import java.nio.file.*;

/** Replays the observed risks; does not simulate flywheel physics or validate wiring. */
public final class PollenHiveDiagnosticsTest {
    private static int checks;
    private static void check(boolean ok,String why) { checks++; if(!ok) throw new AssertionError(why); }
    private static PollenHiveAuto auto(PollenHiveRoute c) {
        PollenHiveAuto a=new PollenHiveAuto(c,new IsHiveReadyForShot(PollenHiveTest.M)); a.start(0); return a;
    }
    private static void unexpectedMotion() {
        for(double[] pose:new double[][]{{2.01,0,0},{0,0,Math.toRadians(-10.1)}}) {
            PollenHiveAuto a=auto(new PollenHiveRoute(PollenHiveRoute.Plan.PRIMARY));
            a.tick(.02,null,0,0,0,0,true);
            PollenHiveAuto.Output o=a.tick(.04,null,pose[0],pose[1],pose[2],1180,true);
            // v62: a bumped match auto goes on (PollenHiveRecoveryTest checks that it still parks).
            check(!o.finished&&o.decision.contains("evaluated=TO_SHOT"),"Bumped at the start: carry on");
            check(!a.tick(.06,null,pose[0],pose[1],pose[2],1180,true).finished,"and it stays running");
            // A bench practice run still stops, so the team inspects the robot.
            PollenHiveRoute bench=new PollenHiveRoute(PollenHiveRoute.Plan.PRIMARY);
            PollenHiveAuto shot=new PollenHiveAuto(bench,new IsHiveReadyForShot(PollenHiveTest.M),PollenHiveAuto.Run.SHOT_ONLY); shot.start(0);
            shot.tick(.02,null,0,0,0,0,true);
            o=shot.tick(.04,null,pose[0],pose[1],pose[2],1180,true);
            check(o.finished&&o.reason.contains("Unexpected motion"),"Practice: unexpected chassis motion stops");
            check(o.forward==0&&o.strafe==0&&o.turn==0&&o.launcher==0&&o.intake==0&&o.agitator==0,"All stopped outputs zero");
            check(shot.tick(.06,null,0,0,0,1180,true).finished,"Abort latched even if pose recovers");
        }
        PollenHiveAuto a=auto(new PollenHiveRoute(PollenHiveRoute.Plan.PRIMARY));
        check(!a.tick(.02,null,.1,0,Math.toRadians(1),0,true).finished,"Small placement noise does not abort");
        PollenHiveRoute delayed=new PollenHiveRoute(PollenHiveRoute.Plan.PRIMARY); delayed.values.set("startDelay", 1);
        check(!auto(delayed).tick(.02,null,3,0,0,0,true).finished,"A push during the start delay does not end a match auto");
    }
    private static void routeDecision() {
        PollenHiveRoute c=new PollenHiveRoute(PollenHiveRoute.Plan.PRIMARY);
        PollenHiveAuto a=auto(c);
        a.tick(.02,null,0,0,0,1180,true);
        PollenHiveAuto.Output o=a.tick(.04,null,0,0,0,1180,true);
        check(o.phase.startsWith("TO_SHOT"),"First drive starts without a coast phase");
        check(o.decision.contains("evaluated=TO_SHOT")&&o.decision.contains("collection_need_s="),"Departure decision retains evaluated phase and budget");
        check(!o.decision.contains("coast_"),"Removed coast gates no longer appear in decisions");
        o=a.stop("Driver STOP");
        check(o.finished&&o.reason.equals("Driver STOP"),"Intentional STOP distinct from fault");
    }
    private static void secondarySpinup() {
        PollenHiveAuto a=auto(new PollenHiveRoute(PollenHiveRoute.Plan.SECONDARY));
        a.tick(.02,null,0,0,0,0,true);
        PollenHiveAuto.Output o=a.tick(.04,null,0,0,0,0,true);
        check(o.phase.startsWith("TO_SHOT")&&o.launcher==1060&&!o.feed,"Healthy Secondary starts spinning before Hive UP");
        o=a.tick(.06,null,0,0,0,0,false);
        check(!o.finished&&o.launcher==0&&!o.feed&&o.forward==0&&o.strafe==0&&o.turn==0,"No position: everything off, but the auto is not over (v62)");
    }
    private static void trace() throws Exception {
        StringWriter out=new StringWriter(); PollenHiveTrace trace=new PollenHiveTrace(out);
        trace.row(0,true,"reason","a,b\"c",1.5);
        check(out.toString().equals("\"reason\",\"a,b\"\"c\",\"1.5000\"\n"),"CSV escaping and stable decimal format");
        trace.close(); int size=out.toString().length(); trace.row(1,true,"ignored");
        check(out.toString().length()==size,"No writes after close");
        Writer broken=new Writer() {
            public void write(char[] c,int o,int n) throws IOException { throw new IOException("disk unavailable"); }
            public void flush() {} public void close() {}
        };
        trace=new PollenHiveTrace(broken); trace.row(0,true,"test");
        check(trace.status.contains("failed"),"Write failure reported without throwing into control loop");
        out=new StringWriter(); trace=new PollenHiveTrace(out);
        char[] big=new char[100000]; java.util.Arrays.fill(big,'x');
        for(int i=0;i<30;i++) trace.row(i,false,new String(big));
        check(trace.status.contains("limit")&&out.toString().length()<=PollenHiveTrace.RUN_LIMIT,"Per-run trace bounded");
        Path dir=Files.createTempDirectory("hive-trace-test");
        try {
            File full=dir.resolve("old.csv").toFile();
            try(RandomAccessFile f=new RandomAccessFile(full,"rw")) { f.setLength(PollenHiveTrace.TOTAL_LIMIT); }
            boolean blocked=false;
            try { new PollenHiveTrace(dir.toFile(),"new"); } catch(IOException ex) { blocked=ex.getMessage().contains("budget"); }
            check(blocked,"Total trace budget prevents creating another run");
            check(full.length()==PollenHiveTrace.TOTAL_LIMIT,"Budget check preserves existing evidence");
            Files.delete(full.toPath());
        } finally { Files.delete(dir); }
    }
    public static void main(String[] args) throws Exception {
        unexpectedMotion(); routeDecision(); secondarySpinup(); trace();
        System.out.println("PASS PollenHiveDiagnosticsTest: "+checks+" checks");
    }
}
