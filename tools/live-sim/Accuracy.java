package frc.robot.kitbot;

import java.io.*;
import java.nio.file.*;
import java.util.*;
import org.frcworldstate.core.Geometry.Vec2;

/** Evaluate both estimators on exactly the same V2 run. Only this scorer sees
 * later ground truth. A completed pickup cancels an outstanding forecast. */
final class Accuracy {
    static final int LEAD=15;
    record Guess(int due,int id,Vec2 frozen,Vec2 coast,double radius,double speedError,double speed,boolean missed){}
    static final class Totals {
        long samples,covered;
        double frozen,coast,speed,staticSpeed;
        void add(Guess g,Vec2 actual){
            samples++;
            double a=actual.subtract(g.frozen).norm(),b=actual.subtract(g.coast).norm();
            frozen+=a*a;coast+=b*b;
            speed+=g.speedError*g.speedError;staticSpeed+=g.speed*g.speed;
            if(b<=g.radius)covered++;
        }
        void write(PrintWriter out,String group){
            if(samples==0)return;
            out.printf(Locale.ROOT,"%s,%d,%.6f,%.6f,%.6f,%.6f,%.6f%n",group,samples,Math.sqrt(frozen/samples),
                Math.sqrt(coast/samples),Math.sqrt(staticSpeed/samples),Math.sqrt(speed/samples),covered/(double)samples);
        }
    }
    static void run(String[] args)throws Exception{
        var net=PickupNet.bundled();
        var all=new Totals();var rolling=new Totals();var lost=new Totals();var both=new Totals();var still=new Totals();
        int count=Integer.parseInt(args[2]),first=Integer.parseInt(args[1]);
        long canceled=0,missing=0,eligible=0;
        for(int seed=first;seed<first+count;seed++){
            var s=new LiveSim();s.roaming(seed,false,net);
            var replay=new Observations(seed,true,true);
            for(int t=-18;t<=0;t++)replay.update(t,s.intake,s.actual(),s.pose().position());
            var pending=new ArrayDeque<Guess>();
            for(int tick=0;tick<3000&&!s.done;tick++){
                if(tick%Observations.PERIOD==0){
                    if(tick>0){
                        for(int id:s.stress.sensor.confirmed)if(!replay.confirmed.contains(id))replay.confirm(id);
                        replay.update(tick,s.intake,s.actual(),s.pose().position());
                    }
                    if(replay.missed!=s.stress.sensor.missed||!replay.seen.equals(s.stress.sensor.seen))
                        throw new AssertionError("unpaired camera history");
                    while(!pending.isEmpty()&&pending.peek().due<=tick){
                        var g=pending.remove();
                        var future=s.intake.balls.get(g.id);
                        if(future==null){canceled++;continue;}
                        all.add(g,future);
                        if(g.missed)lost.add(g,future);
                        if(g.speed>.35){
                            rolling.add(g,future);
                            if(g.missed)both.add(g,future);
                        }
                        if(g.speed<.01)still.add(g,future);
                    }
                    for(int id:s.intake.balls.keySet()){
                        eligible++;
                        var m=replay.memory.get(id);
                        var p=s.observed().balls.get(id);
                        if(m==null||p==null){missing++;continue;}
                        double t=s.elapsed+LEAD*LiveSim.DT;
                        double speed=s.stress.roller.velocity.getOrDefault(id,Roller.ZERO).norm();
                        pending.add(new Guess(tick+LEAD,id,p,m.at(t),m.radius(t),
                            m.speedAt(s.elapsed).norm()-speed,speed,s.elapsed-m.last>.119));
                    }
                }
                s.tick();
            }
            canceled+=pending.size();
        }
        try(var out=new PrintWriter(Files.newBufferedWriter(Path.of(args[3]),StandardOpenOption.CREATE_NEW))){
            out.println("subset,n,v2_position_rmse_m,v3_position_rmse_m,v2_speed_rmse_mps,v3_speed_rmse_mps,v3_coverage");
            all.write(out,"all");rolling.write(out,"rolling");lost.write(out,"missed");both.write(out,"rolling_missed");still.write(out,"stationary");
            if(out.checkError())throw new IOException("forecast output failed");
        }
        System.out.printf("Eligible %d, missing track %d, picked up or run ended %d, scored %d%n",eligible,missing,canceled,all.samples);
    }
}
