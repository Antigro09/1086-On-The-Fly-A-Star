package frc.robot.kitbot;
import java.util.*;
import java.io.*;
import java.nio.file.*;

final class Comparison {
    // Load planner classes and exercise the solver before measuring a scene.
    // Otherwise a cold JVM can spend the first expansion's budget on class loading.
    static void warmUp(){
        for(int i=0;i<3;i++){
            var warm=new LiveSim();warm.learned=true;warm.start(1086,true,true);warm.tick();
        }
    }
    static void batch(String[] args)throws Exception{
        int first=Integer.parseInt(args[1]),runs=Integer.parseInt(args[2]);
        String[] policies={"baseline","model","geometry"};
        boolean training=args[0].equals("--samples");
        boolean v5=args[0].equals("--v5-test");
        boolean v4=v5||args[0].equals("--v4-test");
        boolean free=v4||args[0].equals("--free-test");
        boolean challenge=free||args[0].equals("--stress-test");
        if(training)policies=new String[]{"previous"};
        if(challenge)policies=args.length>4&&args[4].equals("dev")?new String[]{"previous","reactive"}:
            new String[]{"clean","previous","reactive","updated"};
        if(free)policies=args.length>4&&args[4].equals("ablate")
            ?new String[]{"v2","memory","evasion","v3"}:new String[]{"v2","v3"};
        if(v4)policies=args.length>4&&args[4].equals("ablate")
            ?new String[]{"v3","tracking","avoidance","v4"}:new String[]{"v3","v4"};
        if(v5)policies=args.length>4&&args[4].equals("ablate")
            ?new String[]{"v4","exits","selective","walls","v5"}:new String[]{"v4","v5"};
        PickupNet net=free||Arrays.asList(policies).contains("updated")?PickupNet.bundled():null;
        if(Approach.weights==null)throw new IllegalStateException("Comparison requires pickup-v1");
        warmUp();
        try(var out=new PrintWriter(Files.newBufferedWriter(Path.of(args[3]),StandardOpenOption.CREATE_NEW))){
            out.println(training?Approach.STRESS_HEADER:"seed,policy,balls,collected,at5,at10,at15,seconds,completed,approaches,wait_s,detours,min_gap,stops,changes,plans,solve_mean_ms,solve_max_ms,solve_over_20,solve_ms"+
                (challenge?",brakes,missed,attempts,drop_frames,deflections,busy,contacts,traffic_stops,recoveries":"")+(free?",pushes,dodges,reaims":"")+(v4?",ticks,tick_max_ms,ticks_over_20":"")+(v5?",screened,rejected,reranked,wall_approaches,interrupted,evade_ticks,brake_safe_dodges":""));
            for(int i=0;i<runs;i++)for(int j=0;j<policies.length;j++){
                var s=new LiveSim();
                String policy=policies[(i+j)%policies.length];
                s.learned=!policy.equals("baseline");
                s.geometric=policy.equals("geometry");
                if(v5&&!policy.equals("v4")){
                    boolean all=policy.equals("v5");
                    s.fifth(first+i,net,all||policy.equals("exits"),all||policy.equals("selective"),all||policy.equals("walls"));
                }else if(v4&&!policy.equals("v3")){
                    s.experiment(first+i,net,!policy.equals("avoidance"),!policy.equals("tracking"));
                }else if(free){
                    s.roaming(first+i,policy.equals("v3")||policy.equals("memory"),net);
                    s.stress.avoid.adaptive=policy.equals("v3")||policy.equals("evasion");
                }
                else if((challenge||training)&&!policy.equals("clean"))
                    s.challenge(first+i,!policy.equals("previous"),policy.equals("updated")?net:null);
                else s.start(first+i,true,true);
                if(training)s.log=out;
                double total=0,max=0;
                int changes=0,slow=0,ticks=0,longTicks=0,evadeTicks=0;
                long maxTick=0;
                var audit=new DodgeAudit();
                var latencies=new StringJoiner("|");
                int[] counts=new int[3];
                for(int t=1;t<=3000;t++){
                    if(!s.done){
                        int old=s.plans;
                        long start=v4?System.nanoTime():0;
                        if(v5)audit.step(s);else s.tick();
                        if(v4){
                            long duration=System.nanoTime()-start;
                            maxTick=Math.max(maxTick,duration);
                            if(duration>20_000_000L)longTicks++;
                            ticks++;
                            if(v5&&s.stress.avoid.steering!=null)evadeTicks++;
                        }
                        if(s.intake.collected+s.intake.balls.size()!=s.intake.serial)
                            throw new AssertionError("intake lost a ball");
                        if(old!=s.plans){
                            if(s.ms>20)slow++;
                            latencies.add(String.format(Locale.ROOT,"%.3f",s.ms));
                            total+=s.ms;max=Math.max(max,s.ms);
                            if(s.decision!=null&&s.chosen!=s.decision.incumbent())changes++;
                        }
                    }
                    if(t%250==0 && t<=750)counts[t/250-1]=s.intake.collected;
                    if(s.done&&t>=750)break;
                }
                if(training){
                    if(out.checkError())throw new IOException("sample write failed");
                    continue;
                }
                out.printf(Locale.ROOT,"%d,%s,%d,%d,%d,%d,%d,%.2f,%d,%d,%.2f,%d,%.4f,%d,%d,%d,%.3f,%.3f,%d,%s",
                        s.seed,policy,s.intake.serial,s.intake.collected,counts[0],counts[1],counts[2],
                        s.elapsed,s.done&&s.guardStops==0&&s.intake.balls.isEmpty()?1:0,s.finished,s.waited,s.detours,s.minGap,
                        s.guardStops,changes,s.plans,total/s.plans,max,slow,latencies);
                if(challenge){
                    Stress r=s.stress;
                    if(r==null)out.print(",0,0,0,0,0,0,0,0,0");
                    else out.printf(",%d,%d,%d,%d,%d,%d,%d,%d,%d",r.brakes,r.sensor.missed,r.sensor.attempts,
                        r.sensor.lostFrames,r.roller.rejected,r.roller.crowded,r.roller.contacts,s.status.equals("Traffic guard")?1:0,r.recoveries);
                }
                if(free)out.printf(",%d,%d,%d",s.stress.roller.pushes,s.stress.avoid.dodges,s.stress.avoid.reaims);
                if(v4)out.printf(Locale.ROOT,",%d,%.3f,%d",ticks,maxTick/1e6,longTicks);
                if(v5){
                    var e=s.escape;
                    if(e==null)out.print(",0,0,0,0,0");
                    else out.printf(",%d,%d,%d,%d,%d",e.screened,e.rejected,e.reranked,e.wallApproaches,e.interruptions);
                    if(audit.starts!=s.stress.avoid.dodges)throw new AssertionError("dodge audit missed a start");
                    out.print(","+evadeTicks+","+audit.brakeSafe);
                }
                out.println();
                if(out.checkError())throw new IOException("benchmark write failed");
            }
        }
    }
}
