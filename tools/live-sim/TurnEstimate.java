package frc.robot.kitbot;

import org.frcworldstate.core.Geometry.Vec2;
import static frc.robot.kitbot.LiveSim.point;

/** React to direction changes in delivered fixes. No access to the traffic generator. */
final class TurnEstimate extends Roaming.Estimate {
    @Override boolean turnAware(){return true;}
    private final Vec2[] trend={Roller.ZERO,Roller.ZERO};
    private final Vec2[] raw=new Vec2[2];
    @Override void accept(int i,Vec2 z,double time){
        double dt=time-last[i];
        if(dt<=0)return;
        var previous=v[i];
        var predicted=dt>.35?z:p[i].add(previous.scale(dt));
        super.accept(i,z,time);
        if(dt>.35)trend[i]=Roller.ZERO;
        else if(z.subtract(predicted).norm()>.17+.7*dt*dt){
            // A large residual can mean a rebound. Limit the contribution of a single fix.
            v[i]=Roaming.limit(v[i].scale(.28).add(z.subtract(raw[i]).scale(.72/dt)),Roaming.MAX);
            p[i]=z;trend[i]=Roller.ZERO;
        }else{
            double a=1-Math.exp(-dt/.16);
            trend[i]=Roaming.limit(trend[i].scale(1-a).add(v[i].subtract(previous).scale(a/dt)),Crossings.ACCEL);
        }
        raw[i]=z;
    }
    @Override Vec2 at(int i,double time){
        double t=Math.min(1.65,Math.max(0,age(i,time)));
        // Extrapolate measured turning briefly, then coast. Longer predictions
        // are dominated by unknown driver input.
        var vel=Roaming.limit(v[i].add(trend[i].scale(.085+.5*Math.min(t,.28))),Roaming.MAX);
        var q=p[i].add(vel.scale(t));
        return point(Math.max(Roaming.R,Math.min(LiveSim.W-Roaming.R,q.x())),
                     Math.max(Roaming.R,Math.min(LiveSim.H-Roaming.R,q.y())));
    }
    @Override double margin(int i,double time){
        double t=Math.max(0,age(i,time));
        return Math.min(.80,.19+error[i]+.58*t+1.10*t*t);
    }
}
