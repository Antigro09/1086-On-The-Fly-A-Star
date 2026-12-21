package frc.robot.kitbot;

import java.util.*;
import org.frcworldstate.core.Geometry.Vec2;

/** Score paired forecasts for the same two opponent tracks, after 16 ticks. */
final class ApproachAudit {
    private record Pair(int due,int index,Vec2 old,Vec2 next){}
    private final ArrayDeque<Pair> pending=new ArrayDeque<>();
    double previous,current;
    boolean valid;
    long samples;
    double oldSS,newSS;
    void update(LiveSim s,int tick,Traffic baseline,Traffic candidate){
        previous=current=0;valid=false;
        while(!pending.isEmpty()&&pending.peek().due<=tick){
            var f=pending.remove();
            if(f.due!=tick)throw new AssertionError("skipped traffic sample");
            valid=true;
            var actual=s.actual().at(f.index,s.elapsed);
            double a=actual.subtract(f.old).norm(),b=actual.subtract(f.next).norm();
            previous=Math.max(previous,a);current=Math.max(current,b);
            oldSS+=a*a;newSS+=b*b;samples++;
        }
        double t=s.elapsed+16*LiveSim.DT;
        for(int i=0;i<2;i++){
            if(((Roaming.Estimate)baseline).age(i,s.elapsed)>.4)continue;
            pending.add(new Pair(tick+16,i,baseline.at(i,t),candidate.at(i,t)));
        }
    }
}
