package frc.robot.kitbot;

import org.frcworldstate.core.Geometry.Vec2;
import org.frcworldstate.core.MotionFit;

/** Clip to the practice field and widen uncertainty near possible contacts. */
final class BallMemory {
    static final double TTL=MotionFit.TTL;
    final MotionFit fit=new MotionFit(true);
    double last=Double.NEGATIVE_INFINITY,contactRisk;
    void accept(double time,Vec2 z){fit.accept(time,z);last=fit.last();}
    Vec2 at(double t){
        var p=fit.at(t);
        return new Vec2(Math.max(Roller.R,Math.min(LiveSim.W-Roller.R,p.x())),
                        Math.max(Roller.R,Math.min(LiveSim.H-Roller.R,p.y())));
    }
    Vec2 speedAt(double t){return fit.speedAt(t);}
    double radius(double t){return fit.radius(t)+contactRisk*Math.min(.65,Math.max(0,t-last));}
    void assess(double now,Vec2 observer,Traffic robots){
        double gap=observer.subtract(at(now)).norm();
        for(int i=0;i<2;i++)for(int k=0;k<4;k++){
            double t=now+k*.1;
            gap=Math.min(gap,robots.at(i,t).subtract(at(t)).norm());
        }
        contactRisk=Math.min(1.9,Math.max(0,1.45-gap)*2.45);
    }
}
