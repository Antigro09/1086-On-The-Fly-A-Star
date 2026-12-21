package frc.robot.kitbot;

import java.util.*;
import java.util.function.*;
import org.frcworldstate.core.Geometry.Vec2;

/** Replay instrumentation only. The planner has no reference to this observer.
 * Each plotted error belongs to a forecast made exactly 15 ticks earlier. */
final class Readback {
    record Forecast(int tick,int id,Vec2 previous,Vec2 predicted,double radius){}
    final ArrayDeque<Forecast> pending=new ArrayDeque<>();
    Observations previous;
    Forecast scored;
    double oldError,newError;
    int id;
    void reset(LiveSim s){
        previous=new Observations(s.seed,true,false);
        pending.clear();scored=null;
        for(int t=-18;t<0;t++)previous.update(t,s.intake,s.actual(),s.pose().position());
        update(s,0);
    }
    void update(LiveSim s,int tick){
        var camera=s.stress.sensor;
        for(int n:camera.confirmed)if(!previous.confirmed.contains(n))previous.confirm(n);
        previous.update(tick,s.intake,s.actual(),s.pose().position());
        scored=null;
        if(!pending.isEmpty()&&pending.peek().tick==tick){
            var f=pending.remove();
            var p=s.intake.balls.get(f.id);
            if(p!=null){
                scored=f;
                oldError=p.subtract(f.previous).norm();
                newError=p.subtract(f.predicted).norm();
            }
        }
        // Most rapidly moving *estimate*, with a stable tie break.
        id=0;double best=-1;
        for(var e:camera.tracks.balls.entrySet()){
            var m=camera.memory.get(e.getKey());
            if(!previous.tracks.balls.containsKey(e.getKey()))continue;
            double v=m.speedAt(s.elapsed).norm();
            if(v>best){best=v;id=e.getKey();}
        }
        if(id>0){
            double t=s.elapsed+Accuracy.LEAD*LiveSim.DT;
            var m=camera.memory.get(id);
            pending.add(new Forecast(tick+Accuracy.LEAD,id,previous.tracks.balls.get(id),m.at(t),m.radius(t)));
        }
    }
    void send(LiveSim s,ObjDoubleConsumer<String> number,BiConsumer<String,double[]> poses){
        var camera=s.stress.sensor;
        var points=new ArrayList<Vec2>();
        for(var m:camera.memory.values())points.add(m.at(s.elapsed+.30));
        poses.accept("PredictedFuel",LiveSim.poses(points));
        number.accept("Dodges",s.stress.avoid.dodges);
        number.accept("OpponentPushes",s.stress.roller.pushes);
        number.accept("Reaims",s.stress.avoid.reaims);
        number.accept("BallId",id);
        var m=camera.memory.get(id);
        if(m!=null){
            number.accept("SpeedTruthMps",s.stress.roller.velocity.getOrDefault(id,Roller.ZERO).norm());
            number.accept("SpeedFitMps",m.speedAt(s.elapsed).norm());
            number.accept("DecelMps2",m.fit.deceleration());
            number.accept("AgeMs",1000*(s.elapsed-m.last));
        }
        number.accept("ScoredId",scored==null?0:scored.id);
        if(scored!=null){
            number.accept("V2ErrorM",oldError);
            number.accept("V3ErrorM",newError);
            number.accept("AllowanceM",scored.radius);
        }
    }
}
