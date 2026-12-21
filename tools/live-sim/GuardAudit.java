package frc.robot.kitbot;

import java.io.*;
import java.nio.file.*;
import java.util.*;
import org.frcworldstate.core.Geometry.Vec2;
import static frc.robot.kitbot.LiveSim.*;

/** Offline referee. Keep snapshots taken before the rejected tick, since the guard zeros speeds. */
final class GuardAudit {
    record Sample(double time,Vec2 p,Vec2 v,String action,Vec2[] forecast,double[] ages,boolean stale){}
    static Sample before(LiveSim s){
        double t=s.elapsed;
        var obs=s.stress.sensor.robots;
        return new Sample(t,s.pose().position(),point(s.vx,s.vy),
            s.stress.recovering()?"recover":s.stress.avoid.steering!=null?"evade":s.braking?"brake":
            s.wait>.001?"wait":s.route!=null?"follow":"idle",
            new Vec2[]{obs.at(0,t+.32),obs.at(1,t+.32)},new double[]{obs.age(0,t),obs.age(1,t)},s.stress.stale(t));
    }
    static void audit(PrintWriter writer,LiveSim s,double expected){
        var frames=new ArrayDeque<Sample>();
        for(int i=0;i<3000&&!s.done;i++){
            frames.add(before(s));
            if(frames.size()>17)frames.remove();
            s.tick();
        }
        if(s.guardStops==0){
            if(expected>=0)throw new AssertionError("guard did not reproduce "+s.seed);
            return;
        }
        var f=frames.getLast();var past=frames.getFirst();
        if(expected>=0&&Math.abs(expected-f.time)>.001)throw new AssertionError("time changed "+s.seed+" expected "+expected+" observed "+f.time);
        Traffic bots=s.actual();
        int id=0;
        if(bots.at(1,f.time+DT).subtract(f.p).norm()<bots.at(0,f.time+DT).subtract(f.p).norm())id=1;
        var p=bots.at(id,f.time);
        var u=bots.at(id,f.time+DT).subtract(p).scale(1/DT);
        var rel=p.subtract(f.p);
        var n=rel.scale(1/rel.norm());
        var map=s.map();
        int blocked=0;
        for(int i=0;i<16;i++)
            if(!FuelPlanner.clear(s.arena(map),f.p,f.p.add(FuelPlanner.unit(i*Math.PI/8).scale(.65)),map,1))blocked++;
        double error=past.forecast[id].subtract(p).norm();
        int dodging=0,stale=0;
        double turn=0;
        for(var a:frames){
            if(a.action.equals("evade"))dodging++;
            if(a.stale)stale++;
            var prev=bots.at(id,a.time-DT);
            var next=bots.at(id,a.time+DT);
            turn=Math.max(turn,prev.add(next).subtract(bots.at(id,a.time).scale(2)).norm()/DT);
        }
        writer.printf(Locale.ROOT,"%d,%.2f,%s,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%d,%d,%.4f,%.4f,%d%n",
            s.seed,f.time,s.status,f.action,f.p.x(),f.p.y(),f.v.norm(),Roller.dot(n,f.v),-Roller.dot(n,u),
            f.ages[id],error,rel.norm()-Traffic.CONTACT,bots.at(1-id,f.time).subtract(f.p).norm()-Traffic.CONTACT,
            blocked,dodging,stale,turn,past.forecast[id].subtract(f.p).norm()-Traffic.CONTACT,s.intake.collected);
    }
    static void run(String[] args)throws Exception{
        var net=PickupNet.bundled();
        try(var writer=new PrintWriter(Files.newBufferedWriter(Path.of(args[2]),StandardOpenOption.CREATE_NEW))){
            writer.println("seed,time,guard,prior_action,x,y,speed,own_closing,opponent_closing,age,error320,gap,second_gap,blocked_dirs,evading_ticks,stale_ticks,peak_dv,predicted_gap320,collected");
            for(String row:Files.readAllLines(Path.of(args[1]))){
                var c=row.split(",");
                if(!c[1].equals(args[3])||!c[13].equals("1"))continue;
                var s=new LiveSim();
                if(args[3].equals("v5"))s.fifth(Long.parseLong(c[0]),net,true,true,true);
                else if(args[3].equals("v4"))s.experiment(Long.parseLong(c[0]),net,true,true);
                else if(args[3].equals("v3"))s.roaming(Long.parseLong(c[0]),true,net);
                else throw new IllegalArgumentException("use v3, v4 or v5");
                audit(writer,s,Double.parseDouble(c[7]));
            }
            if(writer.checkError())throw new IOException("guard audit failed");
        }
    }
    public static void main(String[] args)throws Exception{run(args);}
}
