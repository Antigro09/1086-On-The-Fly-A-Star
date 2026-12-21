package frc.robot.kitbot;
import java.util.*;
import java.io.*;
import java.nio.file.*;

final class Comparison {
    static void batch(String[] args)throws Exception{
        int first=Integer.parseInt(args[1]),runs=Integer.parseInt(args[2]);
        String[] policies={"baseline","model","geometry"};
        if(Approach.weights==null)throw new IllegalStateException("Comparison requires pickup-v1");
        for(int i=0;i<3;i++){
            var warm=new LiveSim();warm.learned=true;warm.start(1086,true,true);warm.tick();
        }
        try(var out=new PrintWriter(Files.newBufferedWriter(Path.of(args[3]),StandardOpenOption.CREATE_NEW))){
            out.println("seed,policy,balls,collected,at5,at10,at15,seconds,completed,approaches,wait_s,detours,min_gap,stops,changes,plans,solve_mean_ms,solve_max_ms,solve_over_20,solve_ms");
            for(int i=0;i<runs;i++)for(int j=0;j<3;j++){
                var s=new LiveSim();
                String policy=policies[(i+j)%3];
                s.learned=!policy.equals("baseline");
                s.geometric=policy.equals("geometry");
                s.start(first+i,true,true);
                double total=0,max=0;
                int changes=0,slow=0;
                var latencies=new StringJoiner("|");
                int[] counts=new int[3];
                for(int t=1;t<=3000;t++){
                    if(!s.done){
                        int old=s.plans;
                        s.tick();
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
                out.printf(Locale.ROOT,"%d,%s,%d,%d,%d,%d,%d,%.2f,%d,%d,%.2f,%d,%.4f,%d,%d,%d,%.3f,%.3f,%d,%s%n",
                        s.seed,policy,s.intake.serial,s.intake.collected,counts[0],counts[1],counts[2],
                        s.elapsed,s.done&&s.guardStops==0&&s.intake.balls.isEmpty()?1:0,s.finished,s.waited,s.detours,s.minGap,
                        s.guardStops,changes,s.plans,total/s.plans,max,slow,latencies);
                if(out.checkError())throw new IOException("benchmark write failed");
            }
        }
    }
}
