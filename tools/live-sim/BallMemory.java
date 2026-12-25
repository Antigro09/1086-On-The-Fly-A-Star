package frc.robot.kitbot;

import org.frcworldstate.core.Geometry.Vec2;
import org.frcworldstate.core.MotionFit;
import org.frcworldstate.core.RollingFit;
import org.frcworldstate.core.TrackFit;

/** Clip to the practice field and widen uncertainty near possible contacts. */
final class BallMemory {
    static final double TTL=MotionFit.TTL;
    final TrackFit fit;
    BallMemory(){this(false);}
    BallMemory(boolean v4){fit=v4?new RollingFit():new MotionFit(true);}
    void observe(double time,Vec2 z,Vec2 observer){
        fit.observe(time,z,observer==null?.04:.013+.0045*z.subtract(observer).norm());
        last=fit.last();
    }
    double last=Double.NEGATIVE_INFINITY,contactRisk;
    void accept(double time,Vec2 z){fit.accept(time,z);last=fit.last();}
    private double impact;
    private Vec2 kick=Roller.ZERO;
    Vec2 at(double t){
        var p=fit.at(t);
        if(kick!=Roller.ZERO&&t>impact){
            double dt=Math.min(t-impact,kick.norm()/fit.deceleration());
            p=p.add(kick.scale(.66*dt*(1-.5*fit.deceleration()*dt/kick.norm())));
        }
        return new Vec2(Math.max(Roller.R,Math.min(LiveSim.W-Roller.R,p.x())),
                        Math.max(Roller.R,Math.min(LiveSim.H-Roller.R,p.y())));
    }
    Vec2 speedAt(double t){return fit.speedAt(t);}
    double radius(double t){return fit.radius(t)+contactRisk*Math.min(.65,Math.max(0,t-last));}
    // A measured bumper can reach the last fix before the camera sees the
    // displacement. Mix one likely impact with the free roll. Never write
    // the hypothesis back to the track or synthesize a pickup.
    private void contact(double now,Vec2 robot,Vec2 velocity){
        if(velocity.norm()<.55||fit.at(now).subtract(robot).norm()>1.55)return;
        for(double t=Math.max(last,now-.22);t<=now+.21;t+=.025){
            var d=fit.at(t).subtract(robot.add(velocity.scale(t-now)));
            double r=d.norm();
            if(r>Roller.FACE+.025||r<.22)continue;
            var n=d.scale(1/r);
            double approach=Roller.dot(velocity.subtract(fit.speedAt(t)),n);
            if(approach>.6&&(kick==Roller.ZERO||t<impact)){
                impact=t;kick=n.scale(Math.min(3.2,approach));
            }
            return;
        }
    }
    void assess(double now,Vec2 observer,Traffic robots,Vec2 drive){
        kick=Roller.ZERO;
        if(fit instanceof RollingFit){
            contact(now,observer,drive);
            for(int i=0;i<robots.size();i++){
                var q=robots.at(i,now);
                if(fit.at(now).subtract(q).norm()<1.55&&((Roaming.Estimate)robots).age(i,now)<.30)
                    contact(now,q,robots.at(i,now+.10).subtract(q).scale(10));
            }
        }
        double gap=observer.subtract(at(now)).norm();
        for(int i=0;i<robots.size();i++)for(int k=0;k<4;k++){
            double t=now+k*.1;
            gap=Math.min(gap,robots.at(i,t).subtract(at(t)).norm());
        }
        contactRisk=Math.min(1.9,Math.max(0,1.45-gap)*2.45);
    }
}
